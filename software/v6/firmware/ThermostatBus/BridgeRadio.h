#pragma once
// Included inside reporting. Only forward a single standard unicast from
// the coordinator after the SDK has accepted that exact attribute update.
static bool internal=false, candidateValid=false;
static std::atomic<unsigned> received{0};
static std::atomic<bool> grantOpen{false}, reconcile{false};
static std::atomic<unsigned> denied{0};
#ifdef NORMAL_CONTROLS
static std::atomic<unsigned> writeFrames{0},accepted{0},lastAttr{0xffff};
#endif
static bus::ControlRequest candidate{};
#ifdef LATEST_TARGET
static bool followCandidate=false;
#endif
static bus::Preview wall{};
static bus::Policy policy{};
#ifdef SUPERVISED_HEAT_TEST
static int onlyHeat=0;
#endif
static QueueHandle_t inbox=nullptr;
static uint32_t receivedAt=0;
static auto bridgeFlags(unsigned i) {
#if defined(NORMAL_CONTROLS) && !defined(WALL_FAN_CONTROL)
  if(i==6) return static_cast<ezb_zcl_attr_access_t>(EZB_ZCL_ATTR_ACCESS_REPORTING);
#endif
  return static_cast<ezb_zcl_attr_access_t>(EZB_ZCL_ATTR_ACCESS_REPORTING |
    ((i==2 || i==3 || i==5 || i==6)?EZB_ZCL_ATTR_ACCESS_WRITE:0));
}
static bool bridgeRaw(const ezb_zcl_raw_frame_t *r) {
  candidateValid=false;
  if(!r || !r->header) return false;
  auto &h=*r->header;
  if(h.dst_ep==1 && ezb_address_is_short(&h.src_addr,0)) ++received;
#ifdef EDGE_DIAGNOSTICS
  if(h.dst_ep==1 && h.cluster_id==edge_diag::cluster && h.profile_id==EZB_AF_HA_PROFILE_ID &&
     ezb_address_is_short(&h.src_addr,0) && !(h.fc&15) && h.cmd_id==EZB_ZCL_CMD_READ_ATTRIBUTES &&
     r->payload && r->payload_length==2 && !r->payload[0] && !r->payload[1]) ++edgeReads;
#endif
#ifdef NORMAL_CONTROLS
  if(h.dst_ep==1 && h.src_ep==1 && h.profile_id==EZB_AF_HA_PROFILE_ID &&
     ezb_address_is_short(&h.src_addr,0) && !(h.fc&15) &&
     (h.cluster_id==0x201 || h.cluster_id==0x202 || h.cluster_id==0x402) &&
     h.cmd_id==EZB_ZCL_CMD_READ_ATTRIBUTES) recovery.refresh=true;
#endif
  if(h.dst_ep!=1 || (h.cluster_id!=0x201 && h.cluster_id!=0x202) ||
     h.cmd_id!=EZB_ZCL_CMD_WRITE_ATTRIBUTES || (h.fc&15) || h.profile_id!=EZB_AF_HA_PROFILE_ID)
    return false;
  reconcile=true;
#ifdef NORMAL_CONTROLS
  ++writeFrames;
  if(r->payload && r->payload_length>=2) lastAttr=r->payload[0]+256*r->payload[1];
#ifdef DEVKIT_TRACE_RX
  const auto reject=[&](const char *why){
    const auto *a=r->payload;
    int attr=-1,value=-65536;
    if(a && r->payload_length>=2)attr=a[0]+256*a[1];
    if(a && r->payload_length==5 && a[2]==EZB_ZCL_ATTR_TYPE_INT16)value=int16_t(a[3]+256*a[4]);
    if(a && r->payload_length==4 && a[2]==EZB_ZCL_ATTR_TYPE_ENUM8)value=a[3];
    bus::blocks.record(millis(),{h.cluster_id,attr,value},why);
    ++denied;return true;
  };
#endif
#ifndef WALL_FAN_CONTROL
#ifdef DEVKIT_TRACE_RX
  if(h.cluster_id!=0x201)return reject("cluster");
#else
  if(h.cluster_id!=0x201) {++denied;return true;}
#endif
#endif
#endif
#ifdef DEVKIT_TRACE_RX
  if(!r->payload)return reject("empty");
  if(!ezb_address_is_short(&h.src_addr,0) ||
     !ezb_address_is_short(&h.dst_addr,ezb_get_short_address()) || h.src_ep!=1)return reject("address");
  if(phase!=Joined)return reject("offline");
#ifdef LATEST_TARGET
  followCandidate=!grantOpen.load();
  if(followCandidate) {
    if(bus::latest.state==bus::LatestTarget::Closed)return reject(bus::blocks.gate.load());
    if(r->payload_length==4 && r->payload[2]==EZB_ZCL_ATTR_TYPE_ENUM8 &&
       !r->payload[1] && ((h.cluster_id==0x201 && r->payload[0]==0x1c) ||
       (h.cluster_id==0x202 && !r->payload[0]))) {
      bus::latest.cancel();return reject("verifying");
    }
    if(h.cluster_id!=0x201 || r->payload_length!=5 || r->payload[1] ||
       (r->payload[0]!=0x11 && r->payload[0]!=0x12))return reject("verifying");
  }
#else
  if(!grantOpen.load())return reject(bus::blocks.gate.load());
#endif
  const auto invalid=reject;
#else
  const auto invalid=[](const char*){return true;};
  if(!r->payload || !ezb_address_is_short(&h.src_addr,0) ||
     !ezb_address_is_short(&h.dst_addr,ezb_get_short_address()) || h.src_ep!=1 ||
     phase!=Joined || !grantOpen.load()) {++denied;return true;}
#endif
  const uint8_t *p=r->payload;
  if(r->payload_length<4) return invalid("length");
  int attr=p[0]+256*p[1];
#ifdef SUPERVISED_HEAT_TEST
  if(h.cluster_id!=0x201 || attr!=0x12) {++denied;return true;}
#endif
  int val=p[3];
  if(h.cluster_id==0x201 && (attr==0x11 || attr==0x12)) {
    if(r->payload_length!=5 || p[2]!=EZB_ZCL_ATTR_TYPE_INT16) return invalid("format");
    val=int16_t(p[3]+256*p[4]);
    auto v=bus::project(wall,policy,h.cluster_id,attr,val);
#ifdef SUPERVISED_HEAT_TEST
    if(!v.ok || v.heat!=onlyHeat || v.cool!=78 || v.mode || v.fan){++denied;return true;}
#endif
    if(!v.ok) return invalid("policy");
    if((attr==0x12?v.cool!=wall.cool:v.heat!=wall.heat)) {
      int16_t other=bus::centiC(attr==0x12?v.cool:v.heat);
      internal=true;
      auto rc=ezb_zcl_set_attr_value(1,0x201,server,attr==0x12?0x11:0x12,standard,&other,false);
      internal=false;
      if(rc!=EZB_ZCL_STATUS_SUCCESS) return invalid("linked-target");
    }
  } else if(r->payload_length!=4 || p[2]!=EZB_ZCL_ATTR_TYPE_ENUM8 ||
            (h.cluster_id==0x201?attr!=0x1c:attr!=0)) return invalid("format");
  if(!bus::project(wall,policy,h.cluster_id,attr,val).ok) return invalid("policy");
  candidate={h.cluster_id,attr,val}; receivedAt=millis(); candidateValid=true;
  return false;
}
static void bridgeAction(ezb_zcl_core_action_callback_id_t id,void *msg) {
  if(internal || id!=EZB_ZCL_CORE_SET_ATTR_VALUE_CB_ID || !msg) return;
  const auto *m=static_cast<const ezb_zcl_set_attr_value_message_t *>(msg);
  const auto &a=m->in.attribute;
  reconcile=true;
  if(!candidateValid || !a.data.value || m->info.status!=EZB_ZCL_STATUS_SUCCESS ||
     m->info.dst_ep!=1 || m->info.cluster_id!=candidate.cluster || a.id!=candidate.attribute ||
     millis()-receivedAt>250) return;
  candidateValid=false;
  int16_t v=0;
  if(a.data.size==2 && a.data.type==EZB_ZCL_ATTR_TYPE_INT16) memcpy(&v,a.data.value,2);
  else if(a.data.size==1 && a.data.type==EZB_ZCL_ATTR_TYPE_ENUM8) memcpy(&v,a.data.value,1);
  else return;
  if(v!=candidate.value)return;
#ifdef LATEST_TARGET
  if(followCandidate){
    if(phase==Joined && bus::latest.offer(policy,candidate,receivedAt))++accepted;
    else {++denied;bus::blocks.record(millis(),candidate,"pending-closed");}
    return;
  }
#endif
  if(!grantOpen.exchange(false))return;
#ifdef LATEST_TARGET
  bus::latest.begin(wall,policy,candidate);
#endif
#ifdef DEVKIT_TRACE_RX
  bus::blocks.gate="queued";
#endif
  if(!inbox || xQueueSend(inbox,&candidate,0)!=pdTRUE) {
#ifdef LATEST_TARGET
    bus::latest.cancel();
#endif
    failed(23);
  }
#ifdef NORMAL_CONTROLS
  else ++accepted;
#endif
}
