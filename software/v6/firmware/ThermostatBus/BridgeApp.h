#pragma once
#include <Arduino.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include "hal/uart_ll.h"
#include "Bridge.h"
#include "Reporting.h"
#if defined(DEVKIT_ROUTER) && defined(AUTO_RESUME) && !defined(DEVKIT_ROUTER_MIGRATION)
#include "RouterDiagnostics.h"
#define ROUTER_TIMING
#endif
#ifdef DEVKIT_TRACE_RX
#if !defined(ROUTER_TIMING)
#error RX tracing requires a router without migration
#endif
#include "RxTrace.h"
#endif
#ifdef P3C
#if defined(DEVKIT_ROUTER) && (!defined(DEVKIT_TRACE_RX) || !defined(WALL_FAN_CONTROL) || !defined(EDGE_DIAGNOSTICS) || !defined(NORMAL_CONTROLS))
#error P3c router requires the full Test38 feature set
#endif
#include "P3cBoard.h"
#include "PairingReset.h"
#include "SamStore.h"
#include "SetupButton.h"
#ifdef P3C_VERIFY_RECOVERY
#include "P3cRecovery.h"
#endif
#include "esp_flash.h"
#endif
#ifdef AUTO_RESUME
#include "nvs.h"
#include "esp_random.h"
#endif
#if defined(DEVKIT_ROUTER_MIGRATION) && (!defined(DEVKIT_ROUTER) || defined(P3C))
#error Router migration is restricted to the DevKit router
#endif
#if (defined(BRIDGE_PAIRING_TOOL) || defined(DEVKIT_ROUTER_MIGRATION)) && defined(NORMAL_CONTROLS) && !defined(P3C)
#include "nvs.h"
#define USB_PAIRING_REPAIR
#endif

namespace app {
using namespace bus;
static Monitor m;
#ifdef DEVKIT_TRACE_RX
static RxTrace rxTrace;
#endif
static Bridge bridge;
#ifdef ROUTER_TIMING
static RouterTiming timing;
static StatusQueue dashboard;
#endif
#ifdef AUTO_RESUME
static AccessoryBoot startup;
static PollRecovery cooldown;
static bool storageOk=false;
#ifdef P3C
static bool joined();
static p3c::PairingControl pairingControl;
static p3c::ResetResult resetStatus=p3c::ResetResult::None;
static p3c::SamStore samStore;
static bool statusInFlight=false;
static bool setupFlag(bool enable) {
  bridge.sam.mode=enable ? SamSetup::Pending:SamSetup::Cancelled;
  bridge.setupOpen=bridge.prepared=false;
  return samStore.save(bridge.sam,millis());
}
#endif
#ifdef P3C_VERIFY_RECOVERY
static p3c::Recovery recovery;
// A failed storage operation disables automatic restarts, never forces one.
static bool recoveryStore(p3c::Recovery::Action action,uint32_t now) {
  using R=p3c::Recovery;
  nvs_handle_t ns;
  if(nvs_open("wallbridge",NVS_READWRITE,&ns)!=ESP_OK)return false;
  esp_err_t rc=ESP_OK;
  if(action==R::None) {
    uint8_t spent=0;
    rc=nvs_get_u8(ns,"rst_used",&spent);
    if(rc==ESP_ERR_NVS_NOT_FOUND)rc=ESP_OK;
    recovery.spent=spent!=0;
    if(rc==ESP_OK)rc=nvs_get_u64(ns,"last_stop",&recovery.saved);
    if(rc==ESP_ERR_NVS_NOT_FOUND)rc=ESP_OK;
    if(spent>1)rc=ESP_FAIL;
#ifdef P3C_FAULT_TELEMETRY
    if(nvs_get_u16(ns,"diag40",&recovery.history)!=ESP_OK) recovery.importLegacy();
#endif
  } else {
    if(recovery.record)rc=nvs_set_u64(ns,"last_stop",recovery.record);
    if(rc==ESP_OK && action!=R::Save)rc=nvs_set_u8(ns,"rst_used",action==R::Restart);
#ifdef P3C_FAULT_TELEMETRY
    // Record the matching event on existing safe saves. Keep history on rearm.
    if(rc==ESP_OK && (action==R::Save || action==R::Restart))
      rc=nvs_set_u16(ns,"diag40",action==R::Restart ? recovery.routed(R::TimedRestart) : recovery.history);
#endif
    if(rc==ESP_OK)rc=nvs_commit(ns);
    if(rc==ESP_OK){
      if(action!=R::Save)recovery.spent=action==R::Restart;
      if(recovery.record){
        recovery.saved=recovery.record;recovery.record=0;
        recovery.logged=true;recovery.loggedAt=now;
      }
    }
  }
  nvs_close(ns);
  return rc==ESP_OK;
}
#endif
// A deliberate USB stop survives loss of power. Never store a command.
static bool pauseSetting(bool save,bool paused=false) {
  nvs_handle_t ns;
  auto rc=nvs_open("wallbridge",NVS_READWRITE,&ns);
  if(rc!=ESP_OK)return false;
  uint8_t value=paused;
  if(save) {
    rc=nvs_set_u8(ns,"paused",value);
    if(rc==ESP_OK)rc=nvs_commit(ns);
  } else {
    rc=nvs_get_u8(ns,"paused",&value);
    if(rc==ESP_ERR_NVS_NOT_FOUND){value=0;rc=ESP_OK;}
  }
  nvs_close(ns);
  if(rc!=ESP_OK || value>1)return false;
  startup.paused=value;
  return true;
}
#endif
static Echo echo;
static constexpr uart_port_t port=UART_NUM_1;
#ifdef P3C
constexpr int txPin=p3c::tx;
static_assert(p3c::rx==1 && p3c::request==2,"Check P3c UART routing");
static uint32_t flashSize=0;
static unsigned echoOk=0,echoFail=0;
#else
constexpr int txPin=18;
#endif
static bool ready=false;
#ifdef USB_PAIRING_REPAIR
static int pairingClear=0;
#endif
static uint32_t lastByte=0;
static bool quiet() {
  size_t queued=0;
  return !m.partial() && gpio_get_level(GPIO_NUM_1) && !echo.sent.n &&
    uart_get_buffered_data_len(port,&queued)==ESP_OK && !queued &&
    !uart_ll_get_rxfifo_len(UART_LL_GET_HW(port));
}
static bool send(const Packet &p) {
  if(!p.n || !quiet()) return false;
#ifdef P3C
  if(gpio_set_level(GPIO_NUM_2,1)!=ESP_OK)return false;
  delayMicroseconds(3);
  echo.expect(p,millis());
#endif
  int n=uart_write_bytes(port,p.b,p.n);
  auto rc=uart_wait_tx_done(port,pdMS_TO_TICKS(75));
#ifdef P3C
  if(gpio_set_level(GPIO_NUM_2,0)!=ESP_OK)return false;
#endif
  return n==int(p.n) && rc==ESP_OK;
}
static void begin() {
  Serial.begin(115200);
#ifdef ROUTER_TIMING
  bridge.gap.randomWord=[](){return esp_random();};
#endif
#ifdef P3C
  pinMode(p3c::request,OUTPUT);digitalWrite(p3c::request,LOW);
  pinMode(p3c::setupPin,INPUT_PULLUP);
  if(esp_flash_get_physical_size(nullptr,&flashSize)!=ESP_OK || flashSize!=p3c::flashBytes) {
    bridge.stop(Bridge::Transport);return;
  }
#else
  pinMode(2,INPUT);pinMode(0,INPUT);
#endif
  pinMode(1,INPUT_PULLUP);pinMode(txPin,INPUT_PULLUP);
  uart_config_t c{};
  c.baud_rate=38400;c.data_bits=UART_DATA_8_BITS;c.parity=UART_PARITY_DISABLE;
  c.stop_bits=UART_STOP_BITS_1;c.flow_ctrl=UART_HW_FLOWCTRL_DISABLE;c.source_clk=UART_SCLK_DEFAULT;
#ifdef AUTO_RESUME
  startup.paused=true;
#ifdef P3C
  resetStatus=p3c::finishPairingReset();
  storageOk=resetStatus!=p3c::ResetResult::Failed && pauseSetting(false);
#else
  storageOk=pauseSetting(false);
#endif
#ifdef P3C
  storageOk=storageOk && samStore.load(bridge.sam);
#endif
#ifdef P3C_VERIFY_RECOVERY
  recovery.stored=recoveryStore(p3c::Recovery::None,0);
#endif
#ifdef DEVKIT_TRACE_RX
  m.onLoss=[](const uint8_t *p,size_t n,uint32_t t){rxTrace.start(m,p,n,t);};
#endif
  m.onFrame=[](const uint8_t *p,uint32_t t){
    auto before=bridge.statusQueries;
#ifdef P3C
    if((m.samSource || m.diagInUse) && bridge.profile==Bridge::Accessory){
      bridge.stop(Bridge::AddressBusy);
      return;
    }
    if(bridge.initialSearch && !joined() && (be16(p+2)>>8)==0x1f && be16(p)==0x9201){
      bridge.stop(Bridge::Healthy);
      bridge.sam.last=SamSetup::NoLink;
    }
    if(bridge.claimSetup(m,p,t,storageOk && !startup.paused && !pairingControl.pending &&
                         joined() && !cooldown.waiting(t))){
      startup.started=true;
      cooldown.activeSince=t;
    }
#endif
#ifdef ROUTER_TIMING
    timing.observe(bridge,p,t,micros());
#ifdef DEVKIT_TRACE_RX
    rxTrace.valid(m,t);
#endif
#else
    bridge.observe(p,t);
#endif
    if(before!=bridge.statusQueries)
      startup.observe(t,!bridge.gap.warming && !bridge.installing && !bridge.fault);
  };
#else
  m.onFrame=[](const uint8_t *p,uint32_t t){bridge.observe(p,t);};
#endif
  reporting::inbox=xQueueCreate(1,sizeof(ControlRequest));
  ready=reporting::inbox && uart_param_config(port,&c)==ESP_OK &&
    uart_set_pin(port,UART_PIN_NO_CHANGE,1,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)==ESP_OK &&
    uart_driver_install(port,4096,512,0,nullptr,0)==ESP_OK;
  if(!ready) bridge.stop(Bridge::Transport);
}
#ifdef AUTO_RESUME
static bool onNetwork(){
  return reporting::phase==reporting::Joined && !reporting::disconnected;
}
static bool joined(){return onNetwork() && reporting::hubProbe==0;}
#else
static bool joined(){return reporting::phase==reporting::Joined;}
#endif
static bool readyForTelemetry(){
#if defined(AUTO_RESUME) && !defined(P3C)
  return storageOk && onNetwork();
#else
  return joined();
#endif
}
static void status(uint32_t t) {
#ifdef ROUTER_TIMING
  auto &out=dashboard;
  out.reset();
#else
  auto &out=Serial;
#endif
#ifdef P3C
  out.printf("board=P3c flash_bytes=%lu echo_ok=%u echo_fail=%u echo_pending=%d\n",
    (unsigned long)flashSize,echoOk,echoFail,echo.sent.n!=0);
#ifdef AUTO_RESUME
  out.printf("local_reset=%u reset_pending=%d reset_pin=%d reset_state=%u reset_hold_ms=%u reset_last_ms=%u reset_bounces=%u\n",
    unsigned(resetStatus),pairingControl.pending,digitalRead(p3c::setupPin),unsigned(pairingControl.button.state),
    unsigned(p3c::SetupButton::minHoldMs),
    unsigned(pairingControl.button.lastHold),unsigned(pairingControl.button.bounces));
  out.printf("commission_rev=6 auto_setup=%d channel=%u scan_mask=%08lX setup_next=%d setup_open=%d prepared=%d awaiting_wall=%d\n",
    bridge.sam.mode==SamSetup::Pending,onNetwork()?reporting::activeChannel.load():0u,(unsigned long)bridge_radio::mask,
    bridge.sam.mode==SamSetup::Pending,bridge.setupOpen,bridge.prepared,bridge.initialSearch);
  out.printf("sam_mode=%u sam_live=%d sam_status_echoes=%u searches=%u identity_requests=%u accepted=%u sam_last_miss=%s sam_saved_miss=%s sam_store_ok=%d sam_src=%04X sam_saved_src=%04X\n",
    unsigned(bridge.sam.mode),bridge.sam.live,bridge.sam.echoes,bridge.sam.searches,bridge.sam.requests,
    bridge.sam.accepted,SamSetup::name(bridge.sam.last),SamSetup::name(samStore.miss),!samStore.failed,
    unsigned(bridge.sam.source),unsigned(samStore.source));
  out.printf("first_join_attempt=%d steering_status=%d tx_gpio=%d rx_gpio=%d request_gpio=%d\n",
    reporting::firstJoin.load(),reporting::steeringStatus.load(),txPin,p3c::rx,p3c::request);
#endif
#endif
  auto v=bridge.current(t);
  auto &d=bridge.direct;
  const auto &stage=m.obs.samples[Stage];
  out.printf("ThermostatBus rx=1 ready=%d 38400 8N1 bytes=%lu frames=%lu discarded=%lu crc_misses=%lu rejected_rows=%lu\n",
    ready,(unsigned long)m.bytes,(unsigned long)m.frames,(unsigned long)m.discarded,(unsigned long)m.badCrc,(unsigned long)m.rejected);
  out.printf("bridge=1 profile=%u fault=%u warming=%d installing=%d radio=%d error=%d reports=%u identified=%d eligible=%d armed=%d phase=%u reads=%u replies=%u writes=%u verified=%u blocked=%u pending=%04X\n",
    unsigned(bridge.profile),unsigned(bridge.fault),bridge.gap.warming,bridge.installing,
    reporting::phase.load(),reporting::error.load(),reporting::reports,bridge.identified,
    joined() && bridge.eligible(t),bridge.armed,unsigned(bridge.phase),bridge.reads,bridge.answers,
    bridge.writes,bridge.verified,bridge.blocked+reporting::denied.load(),bridge.pending);
  out.printf("sent_ok=%u sent_fail=%u last_status=%d hub_rx=%u addr=%04X parent=%04X lqi=%u rssi=%d\n",
    reporting::confirmed.load(),reporting::undelivered.load(),reporting::lastStatus.load(),
    reporting::received.load(),reporting::localAddr,reporting::parentAddr,reporting::quality,reporting::strength);
  out.printf("announce=%d bound_ok=%u direct_ok=%u\n",reporting::announcement.load(),
    reporting::byBinding.load(),reporting::byDirect.load());
#ifdef NORMAL_CONTROLS
  out.printf("route_refreshes=%u zcl_writes=%u zcl_attr=%04X zcl_accepted=%u\n",
    reporting::routeRefreshes.load(),reporting::writeFrames.load(),
    reporting::lastAttr.load(),reporting::accepted.load());
  out.printf("hub_probe=%d parent_probe=%d tx_dbm=%d rx_idle=%d nwk_events=%u nwk_status=%d unavailable_count=%u unavailable_addr=%d\n",
    reporting::hubProbe.load(),reporting::parentProbe.load(),reporting::powerDbm.load(),reporting::rxIdle.load(),
    reporting::nwkEvents.load(),reporting::networkError.load(),reporting::unreachable.load(),reporting::unavailable.load());
#ifdef AUTO_RESUME
  out.printf("parent_repairs=%u parent_request=%d\n",reporting::parentRepairs.load(),reporting::repairResult.load());
#endif
#ifdef DEVKIT_ROUTER
  out.printf("router_rev=23 router_role=%d child_limit=%d end_children=%d hub_neighbor=%d hub_next_hop=%d\n",
    reporting::role.load(),reporting::childLimit.load(),reporting::endChildren.load(),
    reporting::hubNeighbor.load(),reporting::hubNextHop.load());
#elif defined(AUTO_RESUME) && !defined(P3C)
  out.printf("relay_route=%d relay_state=%d next_hop=%d relay_links=%d hub_lqi=%d child_lqi=%d\n",
    reporting::relayCheck::route.result.load(),reporting::relayCheck::state.load(),
    reporting::relayCheck::via.load(),reporting::relayCheck::links.result.load(),
    reporting::relayCheck::hubQuality.load(),reporting::relayCheck::childQuality.load());
#endif
#endif
  out.printf("id_queries=%u status_queries=%u pushes=%u broadcasts=%u other_updates=%u last_query=%04X last_update=%04X contacts=%u poll_ready=%d\n",
    bridge.identityQueries,bridge.statusQueries,bridge.wallPushes,bridge.broadcasts,bridge.otherWrites,
    unsigned(bridge.lastQuery),unsigned(bridge.lastUpdate),bridge.addressed,bridge.canPoll(t));
  if(bridge.profile==Bridge::Accessory)
    out.printf("wall_push_fresh=%d rows_recent=%d response_queued=%d\n",
      bridge.pushed.fresh(t),bridge.plan.recent(t),bridge.answer.n!=0);
  if(m.rpm.fresh(t))out.printf("candidate rpm=%u\n",m.rpmValue);
  if(m.flow.fresh(t))out.printf("candidate cfm=%u\n",m.flowValue);
  if(m.obs.samples[Request].stamp.fresh(t))out.printf("fan_cmd_cfm=%d\n",m.obs.samples[Request].value);
  if(m.obs.samples[Outdoor].stamp.fresh(t))out.printf("outdoor_F16=%d\n",m.obs.samples[Outdoor].value);
#ifdef WALL_FAN_CONTROL
  out.printf("fan_control=1\n");
#endif
#ifdef EDGE_DIAGNOSTICS
  if(m.obs.samples[Supply].stamp.fresh(t))out.printf("supply_F16=%d\n",m.obs.samples[Supply].value);
  out.printf("edge_cache=%d edge_reads=%u\n",reporting::edgeCache.load(),reporting::edgeReads.load());
#endif
  if(m.obs.samples[CoolByte].stamp.fresh(t))out.printf("cool_call=%d\n",m.obs.samples[CoolByte].value);
  if(stage.stamp.fresh(t))out.printf("stage=%d age_ms=%lu\n",stage.value,(unsigned long)(t-stage.stamp.time));
  if(d.zone.stamp.fresh(t)) out.printf("zone_F100=%d\n",d.zone.value);
  if(d.lower.stamp.fresh(t)) out.printf("low_F100=%d high_F100=%d\n",d.lower.value,d.upper.value);
  if(v.ok && m.pairedRows(t)) out.printf("zone_F100=%d low_F100=%d high_F100=%d mode=%d fan=%d\n",
    m.temp*100,v.heat*100,v.cool*100,v.mode,v.fan);
#ifdef SUPERVISED_HEAT_TEST
  out.printf("heat_test=%d pairs=%d status_recent=%d target_only=%d\n",
    joined()?bridge.testReady(t):0,bridge.pairs,bridge.statusReply.valid && t-bridge.statusReply.time<30000,
    bridge.armed?bridge.testTarget:0);
#endif
#ifdef NORMAL_CONTROLS
  const auto &seen=bridge.lastSeen;
  const auto &want=bridge.lastWanted;
  out.printf("declined=%u settling=%d wanted_heat=%d wanted_cool=%d wanted_mode=%d seen_heat=%d seen_cool=%d seen_mode=%d seen_fan=%d\n",
    bridge.declined,bridge.settling && bridge.busy(),want.heat,want.cool,want.mode,seen.heat,seen.cool,seen.mode,seen.fan);
#ifdef USB_PAIRING_REPAIR
  out.printf("usb_pair_tool=1 pairing_clear=%d\n",pairingClear);
#endif
  out.printf("normal=1 pairs=%d status_recent=%d controls_ready=%d\n",bridge.pairs,
    bridge.statusReply.valid && t-bridge.statusReply.time<30000,reporting::grantOpen.load());
#endif
#ifdef AUTO_RESUME
  out.printf("recovery_rev=21 quick_skips=%u full_waits=%u missed_polls=%u late_ignored=%u following_src=%04X following_dst=%04X\n",
    cooldown.quickCount,cooldown.fullWaits(),cooldown.misses,bridge.lateIgnored,
    unsigned(bridge.followingSrc),unsigned(bridge.followingDst));
  for(unsigned i=0;i<cooldown.count && i<PollRecovery::capacity;++i){
    const auto &e=cooldown.events[(cooldown.count-1-i)%PollRecovery::capacity];
#ifdef LATEST_TARGET
    if(e.fn)out.printf("peer #%u len:%u zero_ack:%d\n",cooldown.count-i,e.length,e.zeroAck);
#endif
    out.printf("event #%u at_ms:%lu cause:%u phase:%u row:%04X elapsed_ms:%lu next:%04X>%04X fn:%u row:%04X wait_ms:%lu crc:%lu dropped:%lu\n",
      cooldown.count-i,(unsigned long)e.at,e.cause,e.phase,e.row,(unsigned long)e.elapsed,
      e.src,e.dst,e.fn,e.other,(unsigned long)e.wait,(unsigned long)e.crc,(unsigned long)e.discarded);
  }
  out.printf("interrupted_targets=%u dropped_phase=%u dropped_row=%04X following_fn=%u following_row=%04X\n",
    cooldown.interruptedTargets,bridge.droppedPhase,bridge.droppedRow,bridge.followingFn,bridge.followingRow);
  out.printf("bus_recoveries=%u bus_wait=%u last_interference=%u\n",cooldown.count,
    cooldown.waiting(t)?unsigned((cooldown.interval-(t-cooldown.since)+999u)/1000u):0u,cooldown.reason);
  out.printf("read_timeouts=%u timeout_row=%04X timeout_phase=%u\n",cooldown.readTimeouts,
    unsigned(bridge.timeoutRow),unsigned(bridge.timeoutPhase));
#ifndef P3C
  out.printf("local_sam=1 offline_sam=1 usb_join=%d steering_status=%d join_count=%u interference=%u\n",
    int(reporting::canRequest(t)), reporting::steeringStatus.load(),reporting::manual.attempts,
    unsigned(bridge.interference));
#endif
  out.printf("auto_resume=1 paused=%d storage_ok=%d auto_started=%d startup_queries=%u retries=%u probes=%u uptime_s=%lu\n",
    startup.paused,storageOk,startup.started,startup.queries,reporting::retries.load(),reporting::probes.load(),(unsigned long)(t/1000));
#endif
#ifdef ROUTER_TIMING
  const auto &g=bridge.gap;
  const uint32_t left=g.warming && t-g.dirty<g.hold ? g.hold-(t-g.dirty) : 0;
  out.printf("rx_rev=26 brief_holds=%u full_holds=%u hold_left=%u usb_overflows=%u\n",
    unsigned(g.briefCount),unsigned(g.fullCount),unsigned((left+999)/1000),out.overflows);
  out.printf("rx_backoffs=%u rx_wait_kind=%u rx_wait_ms=%u rx_bytes=%u rx_crc=%u\n",
    unsigned(g.backoffCount),unsigned(g.wait),unsigned(g.hold),unsigned(g.runBytes),unsigned(g.runCrc));
  out.printf("overlap_030d=%u same_drain=%u sent_030d=%u max_reply_us=%u max_loop_us=%u\n",
    timing.overlaps,timing.together,timing.sent,unsigned(timing.maxReply),unsigned(timing.maxInterval));
  const auto &a=timing.first;
  const auto &b=timing.following;
  out.printf("query_bytes=%u query_offset=%u query_loop_us=%u next_bytes=%u next_offset=%u next_loop_us=%u parse_delta_us=%u same_last=%d\n",
    a.bytes,a.offset,unsigned(a.interval),b.bytes,b.offset,unsigned(b.interval),unsigned(timing.delta),
    timing.overlaps && a.pass==b.pass);
#endif
#ifdef DEVKIT_TRACE_RX
#ifdef LATEST_TARGET
  out.printf("unsent_expired=%u reply_expired=%u coalesced=%u\n",bridge.unsentExpired,bridge.replyExpired,bridge.coalesced);
  bridge.polls.print(out);
  out.printf("room_age_ms=%d zone_age_ms=%d\n",bridge.plan.rowAge(0x3b02,t),bridge.plan.rowAge(0x3b03,t));
  out.printf("kept_030d=%u kept_0104=%u overlap_ready=%u overlap_lost=%u overlap_pending=%d overlap_ms=%u\n",
    bridge.keptStatus,bridge.keptIdentity,bridge.overlapReady,bridge.overlapLost,
    bridge.awaitingStatus,unsigned(bridge.overlapReadyMs));
  out.printf("repeat_quick=%u repeat_full=%u\n",cooldown.repeatQuick,cooldown.repeatFull);
  out.printf("system_checks=%u zone_checks=%u identity_checks=%u\n",cooldown.systemChecks,cooldown.zoneChecks,cooldown.identityChecks);
#ifdef P3C_VERIFY_RECOVERY
  out.printf("restart_used=%d restart_storage=%d watching_fault=%d uncertain_controls=%u saved_fault=%u saved_phase=%u saved_cause=%u saved_row=%04X saved_uptime_s=%u\n",
    recovery.spent,recovery.stored,recovery.observing,cooldown.uncertainControls,
    unsigned(recovery.saved&255),unsigned((recovery.saved>>8)&15),unsigned((recovery.saved>>12)&15),
    unsigned((recovery.saved>>16)&65535),unsigned(recovery.saved>>32));
#ifdef P3C_FAULT_TELEMETRY
  out.printf("short_controls=%u\n",cooldown.shortControls);
  out.printf("fault_history=%04X\n",unsigned(recovery.history));
  out.printf("trace_rev=40 fast_reads=%u rebuild_left=%u target_waiting=%d target_held=%u target_replaced=%u target_advanced=%u target_cancelled=%u\n",
#else
  out.printf("trace_rev=39 fast_reads=%u rebuild_left=%u target_waiting=%d target_held=%u target_replaced=%u target_advanced=%u target_cancelled=%u\n",
#endif
#else
  out.printf("trace_rev=38 fast_reads=%u rebuild_left=%u target_waiting=%d target_held=%u target_replaced=%u target_advanced=%u target_cancelled=%u\n",
#endif
    bridge.fastReads,bridge.rebuildLeft,latest.state==LatestTarget::Pending,latest.held.load(),
    latest.replaced.load(),latest.advanced.load(),latest.cancelled.load());
#else
  out.printf("trace_rev=30 fast_reads=%u rebuild_left=%u\n",bridge.fastReads,bridge.rebuildLeft);
#endif
  blocks.print(out);
  rxTrace.print(out,m);
#endif
  out.println("END");
}
static void usb(uint32_t t) {
  static char buf[48];static unsigned pos=0;static uint32_t at=0;
  if(!Serial.available())return;
  char c=Serial.read();
  if(c=='?' || c=='x') {
    pos=0;
    if(c=='x'){
      reporting::grantOpen=false;bridge.stop(Bridge::Healthy);
#ifdef AUTO_RESUME
      startup={};startup.paused=true;
      storageOk=pauseSetting(true,true);
#ifdef P3C
      storageOk=setupFlag(false) && storageOk;
#endif
#endif
    }
    status(t);return;
  }
  if(c=='!' || t-at>500) pos=0;
  at=t;
  if(!pos && c!='!')return;
  if(c!='\n') {
    if(c<' ' || c>'~' || pos>=sizeof(buf)-1) pos=0;
    else buf[pos++]=c;
    return;
  }
  buf[pos]=0; pos=0;
#ifdef USB_PAIRING_REPAIR
    // USB maintenance image only. Never touch storage while the stack runs.
    if(!strcmp(buf,"!CLEAR-LOCAL-ZIGBEE-PAIRING")) {
      if(ready && t<6000 && reporting::phase==reporting::Boot &&
#ifdef DEVKIT_ROUTER_MIGRATION
         storageOk && !startup.paused && !bridge.fault && !bridge.installing &&
#endif
         bridge.profile==Bridge::Listen && !pairingClear) {
        nvs_handle_t ns;
        esp_err_t rc=nvs_open("zigbee",NVS_READWRITE,&ns);
        if(rc==ESP_OK) {
          rc=nvs_erase_all(ns);
          if(rc==ESP_OK) rc=nvs_commit(ns);
          nvs_close(ns);
        }
        pairingClear=rc==ESP_OK?1:-1;
      }
      status(t);return;
    }
#endif
#ifdef AUTO_RESUME
#ifndef P3C
  if(ready && storageOk && !startup.paused && !bridge.fault && !bridge.installing &&
     !bridge.busy() && !bridge.armed && !bridge.pending && !bridge.answer.n &&
     !strcmp(buf,"!JOIN-ONCE"))reporting::joinOnce();
#endif
#ifdef P3C
  if(ready && storageOk && bridge.profile==Bridge::Listen && !m.bytes && !m.partial() &&
     !bridge.fault && !bridge.installing && quiet()) {
    if(!strcmp(buf,"!SAM-SETUP") && joined() && !startup.paused)
      storageOk=setupFlag(true);
    if(!strcmp(buf,"!SAM-CANCEL")){
      storageOk=setupFlag(false);
    }
  }
#endif
  if(ready && !strcmp(buf,"!ACCESSORY") && startup.paused && !bridge.fault &&
     bridge.profile==Bridge::Listen && !bridge.installing) {
    storageOk=pauseSetting(true,false);
  }
#else
  if(ready && (!strcmp(buf,"!POLL") || !strcmp(buf,"!ACCESSORY"))) {
    auto profile=buf[1]=='P'?Bridge::Telemetry:Bridge::Accessory;
    if(bridge.start(profile,m,t) &&
       uart_set_pin(port,txPin,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)!=ESP_OK)
        bridge.stop(Bridge::Transport);
#ifdef SUPERVISED_HEAT_TEST
  } else if(ready && joined() && (!strcmp(buf,"!TEST69") || !strcmp(buf,"!TEST70")) &&
            esp_zigbee_lock_acquire(pdMS_TO_TICKS(10))) {
    if(bridge.allowTest(t,buf[5]=='6'?69:70)) {
      reporting::wall=bridge.baseline;reporting::policy=bridge.limits;
      reporting::onlyHeat=bridge.testTarget;
      reporting::candidateValid=false;
      reporting::grantOpen=true;
    }
    esp_zigbee_lock_release();
#elif !defined(NORMAL_CONTROLS)
  } else if(ready && joined() && !strncmp(buf,"!ONE ",5)) {
    int a,b,c1,d,g;char extra;
    if(sscanf(buf+5,"%2d %2d %2d %2d %1d%c",&a,&b,&c1,&d,&g,&extra)==5 &&
       a>=45 && b<=85 && a<=b && c1>=55 && d<=90 && c1<=d && g>=1 && g<=6 &&
       esp_zigbee_lock_acquire(pdMS_TO_TICKS(10))) {
      if(bridge.allow(t,{true,a,b,c1,d,g})) {
        reporting::wall=bridge.baseline; reporting::policy=bridge.limits;
        reporting::grantOpen=true;
      }
      esp_zigbee_lock_release();
    }
#endif
  }
#endif
  status(t);
}
static void publish(uint32_t t) {
  Snapshot v=snapshot(bridge.direct,m,t);
  auto &stage=m.obs.samples[Stage]; auto &cool=m.obs.samples[CoolByte];
  if(stage.stamp.fresh(t) && t-stage.stamp.time<20000 && cool.stamp.fresh(t) &&
     t-cool.stamp.time<20000 && m.rpm.fresh(t) && t-m.rpm.time<20000) {
    if(stage.value==3 && !cool.value) v.running=1|(m.rpmValue?4:0);
    // Conventional A/C call on the indoor unit. Candidate until observed.
    if(!stage.value && cool.value==1 && m.obs.nf>2 && m.obs.feedback[2]==1 && m.rpmValue)
      v.running=2|4;
  }
  int mode=-1,fan=-1;
  auto s=bridge.current(t);
  if(s.ok && m.pairedRows(t) && m.roomPeer==0x9201) {
    v.room=centiC(m.temp);v.heat=centiC(s.heat);v.cool=centiC(s.cool);
    mode=s.mode==0?4:s.mode==1?3:s.mode==2?1:0;
#if defined(NORMAL_CONTROLS) && !defined(WALL_FAN_CONTROL)
    fan=s.fan?4:5; // Report continuous operation as On. Only the wall sets speed.
#else
    fan=s.fan?s.fan:5;
#endif
  }
  reporting::service(v,t,mode,fan);
}
static void step() {
  uint32_t t=millis();
  static bool started=false;
#if defined(P3C) && defined(AUTO_RESUME)
  if(ready && storageOk && !started && t>=8000){started=true;reporting::begin();}
#else
  if(ready && !started && t>=8000){started=true;reporting::begin();}
#endif
#ifdef NORMAL_CONTROLS
  static uint32_t lastProbeCheck=0;
#if defined(AUTO_RESUME) && !defined(DEVKIT_ROUTER)
  static uint32_t lastParentCheck=0;
  if(t-lastParentCheck>=1000 && !bridge.busy() && !bridge.pending && !bridge.answer.n && quiet()){
    lastParentCheck=t;reporting::repairParent();
  }
#endif
  bool probe=bridge.profile==Bridge::Listen;
#ifdef AUTO_RESUME
  probe=probe || (!joined() && !bridge.busy() && !bridge.pending && !bridge.answer.n);
#endif
  if(t-lastProbeCheck>=1000 && probe){
    lastProbeCheck=t;reporting::checkRadio(t);
  }
#endif
  m.expire(t);
  uint8_t buf[256];
  int n=ready?uart_read_bytes(port,buf,sizeof buf,0):0;
#ifdef ROUTER_TIMING
  t=millis();
  timing.begin(micros(),n>0?unsigned(n):0u);
#endif
  if(n>0) {
    lastByte=t;
    for(int i=0;i<n;i++){
#ifdef ROUTER_TIMING
      timing.current.offset=unsigned(i+1);
#endif
      auto a=echo.feed(buf[i],t);
#ifdef P3C
      if(a==Echo::Absorb && !echo.sent.n){
        ++echoOk;
        if(statusInFlight && joined() && storageOk && !startup.paused &&
           !m.samSource && !m.diagInUse && !bridge.damaged(m))bridge.statusEcho(t);
        statusInFlight=false;
      }
      if(a==Echo::Collision)++echoFail;
#endif
      if(a==Echo::Collision) bridge.interfered(Bridge::EchoMismatch);
      else if(a==Echo::Forward) m.push(buf[i],t);
    }
  } else if(m.partial() && t-lastByte>=25) m.gap(t);
  if(echo.missed(t)) {
#ifdef P3C
    ++echoFail;
#endif
    echo={};bridge.stop(Bridge::Transport);
  }
#ifdef AUTO_RESUME
  if(reporting::disconnected.exchange(false)) {
#ifdef LATEST_TARGET
    latest.cancel();
#endif
    reporting::grantOpen=false;
    reporting::lastStatus=-1;
    reporting::reconcile=true;
    bridge.tick(m,t,false);
  }
#endif
#if defined(P3C) && defined(AUTO_RESUME)
  if(!echo.sent.n)bridge.abandonSearch(m,t);
  if(bridge.profile==Bridge::Listen && !bridge.fault && bridge.sam.mode==SamSetup::Pending &&
     startup.started)startup.started=false;
  bridge.maintainSetup(m,ready && storageOk && onNetwork() && !startup.paused &&
    !pairingControl.pending && !cooldown.waiting(t));
#endif
  bridge.tick(m,t,joined());
#ifdef AUTO_RESUME
#ifdef P3C_VERIFY_RECOVERY
  recovery.notice(bridge,t);
  const bool uncertain=bridge.lostControl;
#else
  constexpr bool uncertain=false;
#endif
  if(bridge.missedPoll || bridge.missedRead || bridge.interruptedTarget || uncertain) {
    reporting::grantOpen=false;
#ifdef LATEST_TARGET
    if(reporting::lastStatus!=0 || uxQueueMessagesWaiting(reporting::inbox)){
      bridge.dropOverlap();
      bridge.pollLoss=bridge.identityAck=false;
    }
#endif
    if(storageOk && !echo.sent.n && cooldown.defer(bridge,m,startup,t,esp_random())) {
#ifdef P3C_FAULT_TELEMETRY
      recovery.history=recovery.routed(p3c::Recovery::Backoff);
#endif
      reporting::reconcile=true;
    }
    else bridge.interruptedTarget=bridge.missedRead=bridge.missedPoll=false; // A refused recovery remains latched.
#ifdef P3C_VERIFY_RECOVERY
    bridge.lostControl=false;
#endif
#ifdef LATEST_TARGET
    bridge.overlapRows={};
#endif
  }
#endif
#if defined(P3C) || defined(AUTO_RESUME)
  if(reporting::lastStatus!=0)bridge.armed=false;
#endif
#if defined(P3C) && defined(AUTO_RESUME)
  if(ready)pairingControl.sample(t,digitalRead(p3c::setupPin)==LOW);
  if(pairingControl.pending)bridge.armed=false;
#endif
  if(!bridge.armed) reporting::grantOpen=false;
  ControlRequest request{};
  if(ready && xQueueReceive(reporting::inbox,&request,0)==pdTRUE) {
    if(!bridge.armed) bridge.reject(t,request,"grant-lost");
    else bridge.queue(t,request);
#ifdef LATEST_TARGET
    if(bridge.phase!=Bridge::Queued)latest.cancel();
#endif
  }
#ifdef LATEST_TARGET
  if(!ready || !joined() || reporting::lastStatus!=0 || bridge.fault || bridge.installing ||
     bridge.gap.warming || bridge.profile!=Bridge::Accessory ||
     (bridge.phase==Bridge::Rest && !bridge.armed && !uxQueueMessagesWaiting(reporting::inbox)))
    latest.cancel();
  if(bridge.phase==Bridge::Queued && latest.state==LatestTarget::Pending && !bridge.answer.n &&
     esp_zigbee_lock_acquire(0)) {
    bridge.replaceUnsent(t);
    esp_zigbee_lock_release();
  }
#endif
#ifdef NORMAL_CONTROLS
  // No pending request survives disconnection. Issue a new single-use grant
  // only under the stack lock, after the previous command has finished.
  if(ready && joined() && !bridge.armed && bridge.eligible(t) &&
#ifdef P3C
     bridge.sam.live && storageOk && !startup.paused && !m.samSource && !m.diagInUse &&
     !pairingControl.pending && !echo.sent.n && echoOk && reporting::lastStatus==0 &&
#endif
     esp_zigbee_lock_acquire(0)) {
    if(joined() &&
#ifdef AUTO_RESUME
       reporting::lastStatus==0 &&
#endif
       !uxQueueMessagesWaiting(reporting::inbox) && bridge.allow(t,Bridge::operating)) {
      reporting::wall=bridge.baseline;reporting::policy=bridge.limits;
      reporting::candidateValid=false;
#ifdef LATEST_TARGET
      if(bridge.promote(t)) {reporting::grantOpen=false;reporting::reconcile=true;}
      else reporting::grantOpen=bridge.armed;
#else
      reporting::grantOpen=true;
#endif
    }
    esp_zigbee_lock_release();
  }
#endif
#ifdef DEVKIT_TRACE_RX
  if(!reporting::grantOpen.load())
    blocks.gate=!joined()?"offline":reporting::lastStatus!=0?"hub-report":bridge.gateReason(t);
#endif
#ifdef ROUTER_TIMING
  if(!bridge.answer.n && !bridge.pending && !m.partial())dashboard.drain(Serial);
#endif
#ifdef LATEST_TARGET
  bridge.tracePoll(m,t,t-lastByte,onNetwork());
#endif
#if defined(P3C) && defined(AUTO_RESUME)
  // Do not cut across a SAM response, protocol transaction or installation.
  // Only store intent here. The radio namespace is cleared before stack startup.
  if(ready && pairingControl.pending && !n && !uxQueueMessagesWaiting(reporting::inbox) &&
     pairingControl.due(bridge,m,t-lastByte,quiet()) && digitalRead(p3c::setupPin)==HIGH){
    pairingControl.pending=false;
    reporting::grantOpen=false;
    digitalWrite(p3c::request,LOW);
    if(p3c::requestPairingReset()){
      ESP.restart();
    } else {
      resetStatus=p3c::ResetResult::Failed;storageOk=false;
      bridge.stop(Bridge::Transport);
    }
    return;
  }
#endif
  // Defer the large USB status dump while a directed reply is due.
#ifdef P3C_VERIFY_RECOVERY
  const auto action=recovery.step(bridge,m,t,ready && storageOk && !startup.paused &&
    !pairingControl.pending && digitalRead(p3c::setupPin)==HIGH,
    ready && !n && quiet() ? t-lastByte : 0,cooldown.waiting(t));
  if(action!=p3c::Recovery::None && !uxQueueMessagesWaiting(reporting::inbox) && quiet()){
    recovery.stored=recoveryStore(action,t);
    if(action==p3c::Recovery::Restart && recovery.stored) {
      reporting::grantOpen=false;
      digitalWrite(p3c::request,LOW);
      ESP.restart();
    }
    // Flash activity may have consumed the opening. Drain RX again.
    return;
  }
#endif
#if defined(P3C) && defined(AUTO_RESUME)
  // Save only a change, with the bus quiet and no pending transaction.
  // Avoid flash stalls during installer traffic or a directed reply.
  if(storageOk && samStore.due(bridge.sam,t) && ready && !n &&
     !bridge.busy() && !bridge.pending && !bridge.answer.n && !bridge.tx.rows &&
     !bridge.armed && t-lastByte>=100 && quiet() &&
     (!bridge.installing || t-bridge.discovery>=3000u)){
    samStore.save(bridge.sam,t);
    return;
  }
#endif
  if(Serial.available() && !(Serial.peek()=='?' && (bridge.answer.n || bridge.pending || m.partial()))) usb(t);
  else if(ready && !n && quiet()) {
#ifdef AUTO_RESUME
#ifdef P3C
    const bool localReady=storageOk && !startup.paused && readyForTelemetry() && !cooldown.waiting(t);
    if(bridge.prepareSetup(m,t,t-lastByte,localReady) &&
       uart_set_pin(port,txPin,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)!=ESP_OK)
      bridge.stop(Bridge::Transport);
#else
    const bool localReady=AccessoryBoot::devkitReady(storageOk,startup.paused) && !cooldown.waiting(t);
#endif
    if(bridge.profile==Bridge::Listen && startup.resume(bridge,m,t,t-lastByte,localReady)) {
      cooldown.activeSince=t;
      if(uart_set_pin(port,txPin,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)!=ESP_OK)
        bridge.stop(Bridge::Transport);
    }
#endif
    Packet p;
#if defined(P3C) || defined(AUTO_RESUME)
    // Do not launch an already queued control after loss of the linked hub.
    if(bridge.busy() && !joined()) bridge.stop(Bridge::RadioLost);
#endif
#ifdef AUTO_RESUME
    // With no network, only send directed replies. Do not initiate polls.
    if(!onNetwork() && !bridge.answer.n) {delay(1);return;}
#endif
#if defined(P3C) && defined(AUTO_RESUME)
    if(pairingControl.pending && !bridge.answer.n && !bridge.busy()) {delay(1);return;}
#endif
    if(bridge.take(m,t,t-lastByte,p)) {
#ifdef ROUTER_TIMING
      const uint32_t at=micros();
#endif
#if defined(P3C) && defined(AUTO_RESUME)
      statusInFlight=p.n==20 && p.b[7]==6 && be16(p.b)==0x2001 &&
        be16(p.b+9)==0x030d && !bridge.installing;
#endif
      if(!send(p)) bridge.stop(Bridge::Transport);
#ifdef ROUTER_TIMING
      else {
        timing.dispatch(p,at);
#ifdef DEVKIT_TRACE_RX
        rxTrace.sent(p.b,p.n,millis());
#endif
      }
#endif
    }
  }
#ifdef EDGE_DIAGNOSTICS
  // Keep the diagnostic cache current even while control reports are suspended.
  if(!bridge.answer.n && !m.partial() && !echo.sent.n)
    reporting::updateEdge(m,t,edge_diag::status(bridge,t,ready && storageOk,startup.paused,
      t-cooldown.since<cooldown.interval)
#ifdef P3C_FAULT_TELEMETRY
      ,recovery.history
#endif
      );
#endif
  if(readyForTelemetry() && !bridge.pending && !bridge.answer.n && !bridge.busy() && bridge.profile!=Bridge::Listen)
    publish(t);
  delay(1);
}
}
