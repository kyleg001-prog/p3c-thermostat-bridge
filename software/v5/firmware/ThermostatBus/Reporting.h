#pragma once
#include "RadioChannels.h"
#include "Trial.h"
#include <atomic>
#ifdef AUTO_RESUME
#if !defined(WALL_BRIDGE) || !defined(NORMAL_CONTROLS) || defined(BRIDGE_PAIRING_TOOL)
#error Auto resume requires normal controls without the pairing repair tool
#endif
#include "AutoResume.h"
#ifdef P3C
#include "P3cBoard.h"
#include "nvs.h"
#endif
#endif
#include "esp_zigbee.h"
#include "ezbee/zha.h"
#include "ezbee/zcl/cluster/basic_desc.h"
#include "ezbee/zcl/cluster/identify_desc.h"
#include "ezbee/zcl/cluster/thermostat_desc.h"
#include "ezbee/zcl/cluster/fan_control_desc.h"
#include "ezbee/zcl/cluster/temperature_measurement_desc.h"
#ifdef EDGE_DIAGNOSTICS
#if !defined(AUTO_RESUME) || !defined(NORMAL_CONTROLS)
#error Edge diagnostics require normal controls with auto resume
#endif
#include "ezbee/zcl/cluster/custom.h"
#include "EdgeDiagnostics.h"
#endif

namespace reporting {
#ifdef DEVKIT_ROUTER
#if !defined(AUTO_RESUME) || !defined(ZIGBEE_MODE_ZCZR)
#error Select the native router build with automatic recovery
#endif
static std::atomic<int> role{-1},childLimit{-1},endChildren{-1},hubNeighbor{-1},hubNextHop{-1};
// Called under the stack lock or on the Zigbee task. Verify again after NVS restore.
static bool routerConfig() {
  role=int(ezb_nwk_get_device_type());
  childLimit=int(ezb_nwk_get_max_children());
  return role==EZB_NWK_DEVICE_TYPE_ROUTER && childLimit==0;
}
#endif
constexpr auto server=EZB_ZCL_CLUSTER_SERVER;
constexpr auto standard=EZB_ZCL_STD_MANUF_CODE;
#ifdef EDGE_DIAGNOSTICS
static std::atomic<unsigned> edgeReads{0};
static std::atomic<int> edgeCache{-1};
#endif
enum Phase { Boot, Initializing, Joined, Stopped, Steering };
static std::atomic<int> phase{Boot}, error{0};
static unsigned reports=0, checks=0;
static int failed(int e) {error=e; phase=Stopped; return e;}
#ifdef NORMAL_CONTROLS
#include "ReportRecovery.h"
static ReportRecovery recovery;
static std::atomic<int> networkError{-1},unavailable{-1},powerDbm{-128},rxIdle{-1};
static std::atomic<unsigned> nwkEvents{0},unreachable{0};
static std::atomic<int> hubProbe{-1},parentProbe{-1};
#ifdef AUTO_RESUME
static SavedRetry retry;
static ParentLoss parentLoss;
static std::atomic<unsigned> parentRepairs{0};
static std::atomic<int> repairResult{-1};
#ifdef P3C
static p3c::Commission commission;
static std::atomic<bool> firstJoin{false};
// Separate from the Zigbee namespace. Losing network data after a successful
// join must not turn a deployed bridge into a new device on the next boot.
static bool membership(bool remember) {
  nvs_handle_t ns;
  if(nvs_open("wallbridge",NVS_READWRITE,&ns)!=ESP_OK)return false;
  uint8_t value=0;
  auto rc=nvs_get_u8(ns,"member",&value);
  if(rc==ESP_ERR_NVS_NOT_FOUND)rc=ESP_OK;
  if(rc==ESP_OK && !value && remember) {
    value=1;
    rc=nvs_set_u8(ns,"member",value);
    if(rc==ESP_OK)rc=nvs_commit(ns);
  }
  nvs_close(ns);
  if(rc!=ESP_OK || value>1)return false;
  commission.known=value;
  return true;
}
static std::atomic<unsigned> activeChannel{0};
// A saved join and fresh steering both require a separate hub check.
static void connectedP3c(){
  activeChannel=ezb_get_current_channel();
  if(!commission.known && !membership(true)){failed(26);return;}
  retry.connected();error=0;phase=Joined;
}
#endif
static std::atomic<unsigned> retries{0},probes{0};
static std::atomic<bool> disconnected{false};
static uint32_t probeAt=0;
static std::atomic<int> steeringStatus{-1};
#ifndef P3C
// Two separate manual requests at most. Never erase or switch networks.
static std::atomic<bool> joinAvailable{false};
static ManualJoins manual;
static bool canRequest(uint32_t now) {
  return phase==Stopped && manual.ready(now,joinAvailable,error,steeringStatus);
}
static void joinOnce() {
  if(!canRequest(millis()) || !esp_zigbee_lock_acquire(0))return;
  if(AccessoryBoot::mayJoin(canRequest(millis()),
     ezb_bdb_is_factory_new(),ezb_bdb_dev_joined(),
     ezb_bdb_get_commissioning_status()==EZB_BDB_STATUS_IN_PROGRESS)) {
    manual.consume(millis());
    steeringStatus=-1;
    joinAvailable=false;
    error=0;phase=Steering;
    if(ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING)!=EZB_ERR_NONE)
      failed(21);
  }
  esp_zigbee_lock_release();
}
#endif
static void waitForNetwork() {
  parentLoss.clear();
  phase=Initializing;
  disconnected=true;
  hubProbe=-1;parentProbe=-1;
  retry.wait(millis());
}
#endif
static void probed(const ezb_zdo_node_desc_req_result_t *r,void *ctx) {
  auto &result=ctx?parentProbe:hubProbe;
#ifdef AUTO_RESUME
  if(phase!=Joined || result!=-2)return;
#endif
  result=!r?-3:r->error?int(r->error):!r->rsp?-4:int(r->rsp->status);
#ifdef AUTO_RESUME
  if(result==0)parentLoss.clear();
#endif
}
#endif
static bool signalHandler(const ezb_app_signal_t *s) {
  const auto type=ezb_app_signal_get_type(s);
#ifdef NORMAL_CONTROLS
  if(type==EZB_NWK_SIGNAL_NETWORK_STATUS) {
    auto p=static_cast<const ezb_nwk_signal_network_status_params_t *>(ezb_app_signal_get_params(s));
    if(p){networkError=p->status; ++nwkEvents;}
#ifdef AUTO_RESUME
#ifndef DEVKIT_ROUTER
    if(p && phase==Joined && p->status==EZB_NWK_NETWORK_STATUS_PARENT_LINK_FAILURE)
      parentLoss.lost(millis());
#endif
#endif
  }
  if(type==EZB_ZDO_SIGNAL_DEVICE_UNAVAILABLE) {
    auto p=static_cast<const ezb_zdo_signal_device_unavailable_params_t *>(ezb_app_signal_get_params(s));
    if(p){unavailable=p->short_addr; ++unreachable;}
  }
#endif
#ifdef AUTO_RESUME
  // Process the outstanding result after a leave during steering only.
  // A later leave from an established network cannot take this path.
  const bool late=phase==Stopped && error==27 && type==EZB_BDB_SIGNAL_STEERING;
  if(phase==Stopped && !late)return true;
#else
  if(phase==Stopped)return true;
#endif
  if(type==EZB_ZDO_SIGNAL_SKIP_STARTUP && phase==Boot) {
    phase=Initializing;
    if(ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_INITIALIZATION)!=EZB_ERR_NONE) {
#ifdef AUTO_RESUME
      if(!ezb_bdb_is_factory_new())waitForNetwork();else
#endif
      failed(1);
    }
    return true;
  }
  if(type==EZB_BDB_SIGNAL_DEVICE_FIRST_START || type==EZB_BDB_SIGNAL_DEVICE_REBOOT) {
#ifdef DEVKIT_ROUTER
    if(!routerConfig()){failed(28);return true;}
#endif
    auto p=static_cast<const ezb_bdb_signal_simple_params_t *>(ezb_app_signal_get_params(s));
#ifdef AUTO_RESUME
#ifdef P3C
    if(phase!=Initializing)return true;
    const bool fresh=ezb_bdb_is_factory_new();
    switch(commission.init(p && p->status==EZB_BDB_STATUS_SUCCESS,fresh,
                           ezb_bdb_dev_joined(),ezb_get_current_channel())) {
      case p3c::Commission::Pair:
        phase=Steering;firstJoin=true;
        if(ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING)!=EZB_ERR_NONE)failed(21);
        break;
      case p3c::Commission::Connected:connectedP3c();break;
      case p3c::Commission::RetrySaved:waitForNetwork();break;
      default:failed(fresh && commission.known?25:2);break;
    }
    return true;
#else
    if(ezb_bdb_is_factory_new()) {
      failed(25);
      joinAvailable=p && p->status==EZB_BDB_STATUS_SUCCESS;
      return true;
    }
    if(!p || p->status!=EZB_BDB_STATUS_SUCCESS || !ezb_bdb_dev_joined()) {
      waitForNetwork();return true;
    }
    if(!bridge_radio::valid(ezb_get_current_channel())) {failed(2);return true;}
    retry.connected();error=0;phase=Joined;
    return true;
#endif
#else
#ifdef WALL_BRIDGE
    if(phase==Initializing && p && p->status==EZB_BDB_STATUS_SUCCESS && ezb_bdb_is_factory_new()) {
      phase=Steering;
      if(ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING)!=EZB_ERR_NONE) failed(21);
      return true;
    }
#endif
    if(phase!=Initializing || !p || p->status!=EZB_BDB_STATUS_SUCCESS ||
       ezb_bdb_is_factory_new() || !ezb_bdb_dev_joined() || !bridge_radio::valid(ezb_get_current_channel())) failed(2);
    else phase=Joined;
    return true;
#endif
  }
#ifdef WALL_BRIDGE
  if(type==EZB_BDB_SIGNAL_STEERING && (phase==Steering
#ifdef AUTO_RESUME
      || late
#endif
      )) {
    auto p=static_cast<const ezb_bdb_signal_simple_params_t *>(ezb_app_signal_get_params(s));
#if defined(P3C) && defined(AUTO_RESUME)
    steeringStatus=p?int(p->status):-2;
    if(commission.paired(p && p->status==EZB_BDB_STATUS_SUCCESS,ezb_bdb_is_factory_new(),
                         ezb_bdb_dev_joined(),ezb_get_current_channel()))connectedP3c();
    else failed(22);
#else
#ifdef AUTO_RESUME
    steeringStatus=p?int(p->status):-2;
    if(!confirmedSteering(p && p->status==EZB_BDB_STATUS_SUCCESS,ezb_bdb_is_factory_new(),
                          ezb_bdb_dev_joined(),ezb_get_current_channel()))failed(22);
    else {retry.connected();error=0;phase=Joined;}
#else
    if(!p || p->status!=EZB_BDB_STATUS_SUCCESS || !ezb_bdb_dev_joined() || !bridge_radio::valid(ezb_get_current_channel())) failed(22);
    else phase=Joined;
#endif
#endif
    return true;
  }
#endif
#ifndef DEVKIT_ROUTER
  if(type==EZB_ZDO_SIGNAL_PARENT_LOST) {
#ifdef AUTO_RESUME
#ifdef P3C
    if(phase==Steering){failed(22);return true;}
#endif
    waitForNetwork();
    return false;
#else
#ifdef WALL_BRIDGE
    // Allow the stack's normal saved-network recovery. Never start steering
    // from a loss indication. No command grant may survive a disconnection.
    phase=Initializing;
    return false;
#else
    failed(3); return true;
#endif
#endif
  }
#endif
  if(type==EZB_ZDO_SIGNAL_LEAVE) {
    auto p=static_cast<const ezb_zdo_signal_leave_params_t *>(ezb_app_signal_get_params(s));
#ifdef AUTO_RESUME
    if(phase==Steering && p && p->leave_type==EZB_ZDO_LEAVE_TYPE_RESET) {
      failed(27);return true;
    }
    if(p && p->leave_type==EZB_ZDO_LEAVE_TYPE_REJOIN && !ezb_bdb_is_factory_new()){
      waitForNetwork();return false;
    }
#endif
    failed(p && p->leave_type==EZB_ZDO_LEAVE_TYPE_REJOIN ? 24 : 3);
    return true;
  }
  return false;
}
struct Field {
  uint16_t cluster,id;
  int value=-1;
  uint32_t last=0;
};
// Fixed report-only access. Stale and initial values cannot be read by the hub.
static Field attrs[]={{0x201,0},{0x402,0},{0x201,0x12},{0x201,0x11},{0x201,0x29}
#ifdef WALL_BRIDGE
  ,{0x201,0x1c},{0x202,0}
#endif
};
static auto access(bool show) {
  return static_cast<ezb_zcl_attr_access_t>(show ? EZB_ZCL_ATTR_ACCESS_REPORTING : 0);
}
#ifdef WALL_BRIDGE
#include "BridgeRadio.h"
#ifdef NORMAL_CONTROLS
static std::atomic<unsigned> routeRefreshes{0};
#endif
// Confirmation is separate from submission and from the hub's event log.
static std::atomic<unsigned> confirmed{0}, undelivered{0};
static std::atomic<int> lastStatus{-1};
static std::atomic<int> announcement{-1};
static std::atomic<unsigned> byBinding{0},byDirect{0};
static void announced(const ezb_zdo_device_annce_req_result_t *r, void *) {
  announcement=r?int(r->error):-3;
}
static unsigned localAddr=0xffff, parentAddr=0xffff, quality=0;
static int strength=0;
static void delivery(ezb_af_user_cnf_t *cnf, void *binding) {
  if(!cnf) return;
  lastStatus=cnf->status;
#ifdef NORMAL_CONTROLS
  recovery.result(cnf->status==0);
#ifdef AUTO_RESUME
  if(!cnf->status)parentLoss.clear();
#endif
  // A failed report remains due. Select its next value from fresh wall data.
  if(cnf->status && binding) static_cast<Field *>(binding)->value=-1;
#endif
  if(cnf->status) ++undelivered;
  else {
    ++confirmed;
#ifndef NORMAL_CONTROLS
    if(binding) ++byBinding;
    else ++byDirect;
#else
    ++byDirect;
#endif
  }
}
static void linkInfo() {
  localAddr=ezb_get_short_address();
  parentAddr=0xffff; strength=0; quality=0;
  ezb_nwk_info_iterator_t it=EZB_NWK_INFO_ITERATOR_INIT;
  ezb_nwk_neighbor_info_t nbr{};
#ifdef DEVKIT_ROUTER
  int children=0,neighbor=0,hop=-1;
  // The native stack has 64 neighbor slots. An incomplete scan is unknown.
  for(unsigned i=0;i<=64;++i) {
    auto rc=ezb_nwk_get_next_neighbor(&it,&nbr);
    if(rc==EZB_ERR_NOT_FOUND)break;
    if(rc!=EZB_ERR_NONE || i==64){children=neighbor=-1;break;}
    if(nbr.relationship==EZB_NWK_RELATIONSHIP_CHILD &&
       nbr.device_type==EZB_NWK_DEVICE_TYPE_END_DEVICE)++children;
    if(nbr.short_addr==0){neighbor=1;strength=nbr.rssi;quality=nbr.lqi;}
    if(it==EZB_NWK_INFO_ITERATOR_EOT)break;
  }
  it=EZB_NWK_INFO_ITERATOR_INIT;
  ezb_nwk_route_info_t route{};
  for(unsigned i=0;i<64 && ezb_nwk_get_next_route(&it,&route)==EZB_ERR_NONE;++i){
    if(!route.dest_addr && route.flags.status==EZB_NWK_ROUTE_STATE_ACTIVE){
      hop=route.next_hop_addr;break;
    }
    if(it==EZB_NWK_INFO_ITERATOR_EOT)break;
  }
  endChildren=children;hubNeighbor=neighbor;hubNextHop=hop;
#else
  for(unsigned i=0;i<32 && ezb_nwk_get_next_neighbor(&it,&nbr)==EZB_ERR_NONE;++i) {
    if(nbr.relationship==EZB_NWK_RELATIONSHIP_PARENT) {
      parentAddr=nbr.short_addr; strength=nbr.rssi; quality=nbr.lqi;break;
    }
    if(it==EZB_NWK_INFO_ITERATOR_EOT) break;
  }
#endif
}
#ifdef NORMAL_CONTROLS
// While the bus is still passive, test the two Zigbee paths independently.
// Descriptor requests are read-only. Never start pairing or change the wall.
#if defined(AUTO_RESUME) && !defined(P3C) && !defined(DEVKIT_ROUTER)
// DevKit diagnostic. Read only the current parent, at most three routing
// and four link pages per boot. Retain only the coordinator and local link.
namespace relayCheck {
struct Pages {
  std::atomic<int> result{-1};
  unsigned index=0, count=0;
  bool done=false;
  void advance(unsigned start,unsigned n,unsigned total,bool found,unsigned limit) {
    if(start!=index || start+n>total){done=true;result=-4;return;}
    index+=n;
    done=found || !n || index==total || count>=limit;
    result=0;
  }
};
static Pages route,links;
static std::atomic<int> via{-1},state{-1},hubQuality{-1},childQuality{-1};
static unsigned relay=0;
static uint32_t last=0;
static void routes(const ezb_zdo_nwk_mgmt_rtg_req_result_t *r,void *) {
  auto p=r && !r->error?r->rsp:nullptr;
  if(!p || p->status || (p->routing_table_list_count && !p->routing_table_list)){
    route.done=true;route.result=p?int(p->status):r?int(r->error):-3;return;
  }
  for(unsigned i=0;i<p->routing_table_list_count;++i){
    auto &e=p->routing_table_list[i];
    if(!e.dst_addr){via=e.next_hop_addr;state=int(e.route_status);break;}
  }
  route.advance(p->start_index,p->routing_table_list_count,p->routing_table_entries,via>=0,3);
}
static void neighbors(const ezb_zdo_nwk_mgmt_lqi_req_result_t *r,void *) {
  auto p=r && !r->error?r->rsp:nullptr;
  if(!p || p->status || (p->neighbor_table_list_count && !p->neighbor_table_list)){
    links.done=true;links.result=p?int(p->status):r?int(r->error):-3;return;
  }
  for(unsigned i=0;i<p->neighbor_table_list_count;++i){
    auto &e=p->neighbor_table_list[i];
    if(!e.nwk_addr)hubQuality=e.lqa;
    if(e.nwk_addr==localAddr)childQuality=e.lqa;
  }
  links.advance(p->start_index,p->neighbor_table_list_count,p->neighbor_table_entries,
                hubQuality>=0 && childQuality>=0,4);
}
static void sample(uint32_t t){
  if(!parentAddr || parentAddr>=0xfff8 || parentProbe!=0 || hubProbe<=0 ||
     probes<2 || confirmed || t-last<5000 || (relay && relay!=parentAddr) ||
     route.result==-2 || links.result==-2 || (route.done && links.done))return;
  relay=parentAddr;last=t;
  auto &page=route.done?links:route;
  page.result=-2;++page.count;
  ezb_err_t rc;
  if(!route.done){
    static ezb_zdo_nwk_mgmt_rtg_req_t q{};
    q.dst_nwk_addr=relay;q.field.start_index=page.index;q.cb=routes;
    rc=ezb_zdo_nwk_mgmt_rtg_req(&q);
  }else{
    static ezb_zdo_nwk_mgmt_lqi_req_t q{};
    q.dst_nwk_addr=relay;q.field.start_index=page.index;q.cb=neighbors;
    rc=ezb_zdo_nwk_mgmt_lqi_req(&q);
  }
  if(rc!=EZB_ERR_NONE){page.done=true;page.result=int(rc);}
}
}
#endif
#if defined(AUTO_RESUME) && !defined(DEVKIT_ROUTER)
// Take the stack lock between wall transactions. Address only this
// end device. Rejoin the saved network without initiating new steering.
static void repairParent() {
  if(phase!=Joined || !esp_zigbee_lock_acquire(0))return;
  if(!parentLoss.due(millis())){esp_zigbee_lock_release();return;}
  const auto self=ezb_get_short_address();
  const uint32_t now=millis();
  if(phase==Joined && parentLoss.due(now) && self && self<0xfff8 &&
     !ezb_bdb_is_factory_new() && ezb_bdb_dev_joined() && bridge_radio::valid(ezb_get_current_channel()) &&
     ezb_bdb_get_commissioning_status()!=EZB_BDB_STATUS_IN_PROGRESS &&
     !uxQueueMessagesWaiting(inbox)) {
    static ezb_zdo_nwk_mgmt_leave_req_t q{};
    q.dst_nwk_addr=self;
    q.field.remove_children=false;
    q.field.rejoin=true;
    parentLoss.requested(now);++parentRepairs;
    grantOpen=false;candidateValid=false;lastStatus=-1;
    auto rc=ezb_zdo_nwk_mgmt_leave_req(&q);
    repairResult=int(rc);
    if(rc==EZB_ERR_NONE && phase==Joined)waitForNetwork();
  }
  esp_zigbee_lock_release();
}
#endif
static void checkRadio(uint32_t t) {
#ifdef AUTO_RESUME
  if((phase!=Joined && phase!=Initializing) || !esp_zigbee_lock_acquire(0))return;
  if(phase==Initializing && retry.take(millis())) {
    if(ezb_bdb_is_factory_new())failed(25);
    else if(ezb_bdb_get_commissioning_status()!=EZB_BDB_STATUS_IN_PROGRESS) {
      ++retries;
      ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_INITIALIZATION);
    }
  }
  if(phase!=Joined || t<15000) {esp_zigbee_lock_release();return;}
#else
  if(phase!=Joined || t<15000 || t>55000 || !esp_zigbee_lock_acquire(0))return;
#endif
  if(ezb_bdb_dev_joined() && bridge_radio::valid(ezb_get_current_channel())) {
    linkInfo();
#ifdef P3C
    activeChannel=ezb_get_current_channel();
#endif
    int8_t p=0;ezb_get_tx_power(&p);powerDbm=p;rxIdle=ezb_get_rx_on_when_idle();
#ifdef DEVKIT_ROUTER
    constexpr bool parent=false;
    if(!routerConfig()){failed(28);esp_zigbee_lock_release();return;}
    if(hubProbe!=0 && hubProbe!=-1 && hubProbe!=-2 && t-probeAt>=30000)hubProbe=-1;
#else
    bool parent=t>=31000;
#ifdef AUTO_RESUME
    parent=hubProbe==0 && parent;
#ifndef P3C
    // Sample the relay once during the normal wait between hub attempts.
    relayCheck::sample(t);
    if(t>=31000 && hubProbe>0 && parentProbe==-1 && t-probeAt<30000 &&
       parentAddr && parentAddr<0xfff8) parent=true;
#endif
    if(!parent && hubProbe!=-1 && hubProbe!=-2 && t-probeAt>=30000)hubProbe=-1;
#endif
#endif
    auto &result=parent?parentProbe:hubProbe;
    uint16_t dst=parent?parentAddr:0;
    if(result==-1 && dst<0xfff8 && (!parent || dst)) {
      static ezb_zdo_node_desc_req_t requests[2]{};
      auto &q=requests[parent];
      q.dst_nwk_addr=q.field.nwk_addr_of_interest=dst;
      q.cb=probed;q.user_ctx=parent?&q:nullptr;
      result=-2;
#ifdef AUTO_RESUME
      if(!parent){++probes;probeAt=t;}
#endif
      auto rc=ezb_zdo_node_desc_req(&q);
      if(rc!=EZB_ERR_NONE) result=int(rc);
    }
  }
  esp_zigbee_lock_release();
}
#endif
#endif
#ifdef EDGE_DIAGNOSTICS
static bool edgeAvailable=false;
static void updateEdge(const bus::Monitor &m,uint32_t now,edge_diag::State state
#ifdef P3C_FAULT_TELEMETRY
                       ,uint16_t history
#endif
                       ) {
  static uint32_t previous=0;
  if(phase!=Joined || now-previous<1000 || !esp_zigbee_lock_acquire(0))return;
  previous=now;
#ifdef LATEST_TARGET
  // Zigbee callbacks and the cached status update share the stack lock.
  bus::latest.expire(millis());
  if(state==edge_diag::Pending && bus::latest.state==bus::LatestTarget::Accepting)
    state=edge_diag::Verifying;
#endif
  if(edgeAvailable) {
#ifdef P3C_FAULT_TELEMETRY
    auto value=edge_diag::withHistory(edge_diag::encode(m,now,state),history);
#else
    auto value=edge_diag::encode(m,now,state);
#endif
    // Descriptor setters are only valid before endpoint registration. Update
    // the local cache at runtime, keeping remote access read-only. Suppress
    // control callbacks just as we do for our own standard attribute updates.
    const bool wasInternal=internal;
    internal=true;
    const auto rc=ezb_zcl_set_attr_value(1,edge_diag::cluster,server,
      edge_diag::attribute,standard,&value,false);
    internal=wasInternal;
    edgeCache=rc==EZB_ZCL_STATUS_SUCCESS?1:0;
  } else {
    edgeCache=0;
  }
  esp_zigbee_lock_release();
}
#endif
static bool endpoint() {
  static ezb_af_ep_config_t cfg={};
  cfg.ep_id=1; cfg.app_profile_id=EZB_AF_HA_PROFILE_ID; cfg.app_device_id=EZB_ZHA_THERMOSTAT_DEVICE_ID;
  auto dev=ezb_af_create_device_desc();
  auto ep=ezb_af_create_endpoint_desc(&cfg);
  static ezb_zcl_basic_cluster_config_t bc={3,1};
  static ezb_zcl_thermostat_cluster_config_t hc={INT16_MIN,4,0};
  static ezb_zcl_temperature_measurement_cluster_config_t tc={INT16_MIN,-1000,5000};
#ifdef WALL_FAN_CONTROL
  static ezb_zcl_fan_control_cluster_config_t fc={5,2}; // Auto, Low/Medium/High/Auto
#else
  static ezb_zcl_fan_control_cluster_config_t fc={0,4};
#endif
  auto b=ezb_zcl_basic_create_cluster_desc(&bc,server);
  auto i=ezb_zcl_identify_create_cluster_desc(nullptr,server);
  auto h=ezb_zcl_thermostat_create_cluster_desc(&hc,server);
  auto t=ezb_zcl_temperature_measurement_create_cluster_desc(&tc,server);
  auto f=ezb_zcl_fan_control_create_cluster_desc(&fc,server);
  if(!dev||!ep||!b||!i||!h||!t||!f) return false;
  static char maker[]="\011P3cBridge", name[]="\016Thermostat-P3c";
  static_assert(sizeof(maker)==11 && sizeof(name)==16,"Basic identifier lengths");
  if(ezb_zcl_basic_cluster_desc_add_attr(b,EZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID,maker)!=EZB_ERR_NONE ||
     ezb_zcl_basic_cluster_desc_add_attr(b,EZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID,name)!=EZB_ERR_NONE) return false;
  static int16_t empty[3]={INT16_MIN,INT16_MIN,0};
  for(unsigned k=0;k<5;k++) {
    auto &x=attrs[k];
    if(k>=2 && !ezb_zcl_cluster_get_attr_desc(h,x.id,standard) &&
       ezb_zcl_thermostat_cluster_desc_add_attr(h,x.id,&empty[k-2])!=EZB_ERR_NONE) return false;
    auto a=ezb_zcl_cluster_get_attr_desc(k==1?t:h,x.id,standard);
    if(!a || ezb_zcl_attr_desc_set_access(a,
#ifdef WALL_BRIDGE
      bridgeFlags(k)
#else
      access(true)
#endif
    )!=EZB_ERR_NONE) return false;
  }
  for(auto c:{h,f}) {
    auto a=ezb_zcl_cluster_get_attr_desc(c,c==h?0x1c:0,standard);
    if(!a || ezb_zcl_attr_desc_set_access(a,
#ifdef WALL_BRIDGE
      bridgeFlags(c==h?5:6)
#else
      access(false)
#endif
    )!=EZB_ERR_NONE) return false;
  }
#ifdef WALL_BRIDGE
  ezb_zcl_raw_command_handler_register(bridgeRaw);
  ezb_zcl_core_action_handler_register(bridgeAction);
#endif
  for(auto c:{b,i,h,f,t}) if(ezb_af_endpoint_add_cluster_desc(ep,c)!=EZB_ERR_NONE) return false;
#ifdef EDGE_DIAGNOSTICS
  static ezb_zcl_custom_cluster_config_t diagConfig={edge_diag::cluster,nullptr,nullptr};
#ifdef P3C_FAULT_TELEMETRY
  static edge_diag::HistorySnapshot initial;
#else
  static edge_diag::Snapshot initial={28,"B10000000080008000FFFFFFFFF0"};
#endif
  auto extra=ezb_zcl_custom_create_cluster_desc(&diagConfig,server);
  edgeAvailable=extra && ezb_zcl_custom_cluster_desc_add_attr(extra,edge_diag::attribute,
    EZB_ZCL_ATTR_TYPE_STRING,EZB_ZCL_ATTR_ACCESS_READ_ONLY,&initial)==EZB_ERR_NONE &&
    ezb_af_endpoint_add_cluster_desc(ep,extra)==EZB_ERR_NONE;
#endif
  return ezb_af_device_add_endpoint_desc(dev,ep)==EZB_ERR_NONE && ezb_af_device_desc_register(dev)==EZB_ERR_NONE;
}
static void task(void *) {
  static esp_zigbee_config_t cfg={};
#ifdef DEVKIT_ROUTER
  cfg.device_config.device_type=EZB_NWK_DEVICE_TYPE_ROUTER;
  cfg.device_config.zczr_config.max_children=0;
#else
  cfg.device_config.device_type=EZB_NWK_DEVICE_TYPE_END_DEVICE;
  cfg.device_config.zed_config.ed_timeout=EZB_NWK_ED_TIMEOUT_64MIN;
  cfg.device_config.zed_config.keep_alive=3000;
#endif
  cfg.platform_config.storage_partition_name="nvs";
  cfg.platform_config.radio_config.radio_mode=ESP_ZIGBEE_RADIO_MODE_NATIVE;
  if(esp_zigbee_init(&cfg)!=ESP_OK || ezb_app_signal_add_handler(signalHandler)!=EZB_ERR_NONE) failed(4);
#ifdef DEVKIT_ROUTER
  else if(!routerConfig())failed(28);
#endif
  else {
#ifdef DEVKIT_ROUTER
    // Use the saved network and advertise the new role without opening it.
    ezb_bdb_set_router_rejoin_required(true);
#endif
    ezb_aps_secur_enable_distributed_security(false);
#ifdef NORMAL_CONTROLS
#if defined(AUTO_RESUME) && (!defined(P3C) || defined(DEVKIT_ROUTER))
    // Match the tested channel dwell on both router boards.
    ezb_bdb_set_scan_duration(3);
#else
    // Allow one second to collect beacons on the selected channel.
    ezb_bdb_set_scan_duration(6);
#endif
#endif
    if(ezb_bdb_set_primary_channel_set(bridge_radio::mask)!=EZB_ERR_NONE || !endpoint()) failed(5);
    else if(esp_zigbee_start(false)!=ESP_OK) failed(6);
    else {
      ezb_set_rx_on_when_idle(true);
      esp_zigbee_launch_mainloop();
      failed(7);
    }
  }
  vTaskDelete(nullptr);
}
static void begin() {
#if defined(P3C) && defined(AUTO_RESUME)
  if(!membership(false)){failed(26);return;}
#endif
  if(xTaskCreate(task,"Reports",12288,nullptr,5,nullptr)!=pdPASS) failed(8);
}
static void service(bus::Snapshot v,uint32_t t,int mode=-1,int fan=-1) {
  static uint32_t prev=0;
  if(phase!=Joined || t-prev<250 || !esp_zigbee_lock_acquire(0)) return;
  prev=t;
#ifdef WALL_BRIDGE
#ifdef NORMAL_CONTROLS
  if(recovery.consumeRefresh(t)) reconcile=true;
#endif
  if(reconcile.exchange(false)) for(auto &x:attrs) x.value=-1;
  // Announce once on the saved network to refresh the route to the hub.
  bool repair=false;
#ifdef NORMAL_CONTROLS
  repair=announcement>=0 && recovery.due(t);
#endif
  if((announcement==-1 || repair) && ezb_bdb_dev_joined() && bridge_radio::valid(ezb_get_current_channel())) {
#ifdef NORMAL_CONTROLS
    recovery.announced(t,repair);
    if(repair) {++routeRefreshes;reconcile=true;}
#endif
    static const ezb_zdo_device_annce_req_t announce{announced,nullptr};
    announcement=-2;
    auto rc=ezb_zdo_device_annce_req(&announce);
    if(rc!=EZB_ERR_NONE) announcement=int(rc);
    esp_zigbee_lock_release();
    return;
  }
#ifdef NORMAL_CONTROLS
  if(!recovery.canSend(t)) {esp_zigbee_lock_release();return;}
#else
  static uint32_t lastSubmission=0;
  if(t-lastSubmission<1300) {esp_zigbee_lock_release();return;}
#endif
#endif
  if(!ezb_bdb_dev_joined() || !bridge_radio::valid(ezb_get_current_channel())) {
#ifdef AUTO_RESUME
    if(!ezb_bdb_dev_joined() && !ezb_bdb_is_factory_new())waitForNetwork();else
#endif
    failed(9);
  }
  const int values[]={v.room,v.room,v.heat,v.cool,v.running,mode,fan};
  constexpr unsigned fieldCount=sizeof(attrs)/sizeof(attrs[0]);
  static unsigned first=0;
  for(unsigned offset=0;offset<fieldCount && phase==Joined;offset++) {
    unsigned k=(first+offset)%fieldCount;
    auto &x=attrs[k];
    int16_t val=values[k], back=0;
    if(val==x.value && (val<0 || t-x.last<45000)) continue;
    auto a=ezb_zcl_get_attr_desc(1,x.cluster,server,x.id,standard);
    if(!a || ezb_zcl_attr_desc_get_value_size(a)!=(k<5?2:1)) {failed(10+k);break;}
    if(val<0) {
      x.value=-1;continue;
    }
#ifdef WALL_BRIDGE
    internal=true;
#endif
    const auto status=ezb_zcl_set_attr_value(1,x.cluster,server,x.id,standard,&val,false);
#ifdef WALL_BRIDGE
    internal=false;
#endif
    if(status!=EZB_ZCL_STATUS_SUCCESS) {failed(1000+int(status)*10+k);break;}
    const auto flags=ezb_zcl_attr_desc_get_access(a);
    auto expected=access(true);
#ifdef WALL_BRIDGE
    expected=bridgeFlags(k);
#endif
    if((flags & (access(true)|EZB_ZCL_ATTR_ACCESS_READ|EZB_ZCL_ATTR_ACCESS_WRITE))!=expected) {failed(5000+int(flags)*10+k);break;}
    if(ezb_zcl_attr_desc_get_value(a,&back)!=EZB_ERR_NONE) {failed(60+k);break;}
    if(back!=val) {failed(70+k);break;}
    ++checks;
    ezb_zcl_report_attr_cmd_t req{};
    ezb_address_set_short(&req.cmd_ctrl.dst_addr,0);
    req.cmd_ctrl.dst_ep=1;
    req.cmd_ctrl.src_ep=1;
    req.cmd_ctrl.cluster_id=x.cluster;
    req.cmd_ctrl.manuf_code=standard;
    req.cmd_ctrl.fc.direction=EZB_ZCL_CMD_DIRECTION_TO_CLI;
#ifdef WALL_BRIDGE
    if(k==0) linkInfo();
    req.cmd_ctrl.cnf_ctx.cb=delivery;
    // Use the stock thermostat driver's bindings on the first cycle. Keep
    // a direct coordinator path for the measurement cluster and alternate
    // cycles until we know each attribute can reach the hub.
#ifndef NORMAL_CONTROLS
    if(k!=1 && (!x.last || ((t/45000u)%2==0 && byBinding.load()))) {
      ezb_address_set_none(&req.cmd_ctrl.dst_addr);
      req.cmd_ctrl.dst_ep=0;
      req.cmd_ctrl.cnf_ctx.user_ctx=&x;
    }
#else
    // Use endpoint 1 at the coordinator even on the first report after restart.
    first=(k+1)%fieldCount;
    req.cmd_ctrl.cnf_ctx.user_ctx=&x;
    recovery.sent(t);
#endif
#endif
    req.payload.attr_id=x.id;
    x.value=val;x.last=t;
    auto rc=ezb_zcl_report_attr_cmd_req(&req);
    if(rc!=EZB_ERR_NONE) {failed(100+int(rc));break;}
    ++reports;
#ifdef WALL_BRIDGE
#ifndef NORMAL_CONTROLS
    lastSubmission=t;
#endif
    break;
#endif
  }
  esp_zigbee_lock_release();
}
}
