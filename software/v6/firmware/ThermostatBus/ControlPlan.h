#pragma once
#include "Preview.h"
#include "Fields.h"

// Transport-independent. No serial interface, discovery response or retries.
// Row layout reference: https://github.com/nebulous/infinitesp
namespace bus {
struct ControlRequest {
  int cluster, attribute, value; // decoded Zigbee values, temperatures in 0.01 C
};

// Direct reads support a target calculation only. Unknown mode and fan stay unknown.
inline Preview directPreview(const DirectSamples &s,uint32_t now,Policy p,ControlRequest r) {
  if(r.cluster!=0x201 || (r.attribute!=0x11 && r.attribute!=0x12) ||
     !s.lower.stamp.fresh(now) || !s.upper.stamp.fresh(now) ||
     s.lower.stamp.time!=s.upper.stamp.time || s.lower.value%100 || s.upper.value%100)
    return {};
  return project({true,s.lower.value/100,s.upper.value/100,-1,-1},p,r.cluster,r.attribute,r.value);
}

// Row bodies only. A complete zone image may contain private labels. Never log it.
struct Candidate {
  uint8_t zones[150]={}; // 3B03
  uint8_t system[29]={}; // 3B02, mode only
  unsigned rows=0;
};
class ControlPlan {
 public:
  enum class Result { Empty, Ready, Rejected, Unchanged, Pending, Confirmed, Mismatch, TimedOut };
  static constexpr uint32_t deadline=30000;
 private:
  uint8_t room[29]={}, zone[150]={};
  Stamp roomTime,zoneTime;
  Preview expected{};
  Result state=Result::Empty;
  uint32_t started=0;
  bool modeRequest=false;
  void invalidate() {
    roomTime.valid=zoneTime.valid=false;
    memset(room,0,sizeof room); memset(zone,0,sizeof zone);
  }
  bool fresh(uint32_t now) const { return roomTime.fresh(now) && zoneTime.fresh(now); }
  Preview actual() const { return {true,zone[12],zone[20],room[22]&15,zone[3]}; }
 public:
#ifdef NORMAL_CONTROLS
  // Used on a copy to inspect a complete snapshot before judging adoption.
  void cancelExpectation(){if(state==Result::Pending) state=Result::Ready;}
#endif
  Preview current(uint32_t t) const { return fresh(t)?actual():Preview{}; }
  int rowAge(uint16_t reg,uint32_t t) const {
    if(reg!=0x3b02 && reg!=0x3b03)return -1;
    const auto &stamp=reg==0x3b02?roomTime:zoneTime;
    return stamp.fresh(t)?int(t-stamp.time):-1;
  }
  bool recent(uint32_t t) const {
    return fresh(t) && t-roomTime.time<25000 && t-zoneTime.time<25000;
  }
  bool copyRow(bool sys,uint8_t *out,uint32_t t) const {
    if(!(sys?roomTime:zoneTime).fresh(t)) return false;
    memcpy(out,sys?room:zone,sys?sizeof room:sizeof zone);
    return true;
  }
  Result poll(uint32_t now) {
    if(state==Result::Pending && now-started>=deadline) {
      state=Result::TimedOut;
      invalidate();
    }
    if(!fresh(now)) {
      if(roomTime.valid && !roomTime.fresh(now)) {roomTime.valid=false;memset(room,0,sizeof room);}
      if(zoneTime.valid && !zoneTime.fresh(now)) {zoneTime.valid=false;memset(zone,0,sizeof zone);}
      if(state==Result::Ready) state=Result::Empty;
    }
    return state;
  }

  // Input must be a candidate accessory snapshot, including framing and CRC.
  // Reject diagnostic replies, reflected requests, partial changes and non-zone-1 data.
  bool ingest(const uint8_t *frame,size_t size,uint32_t now) {
    poll(now);
    auto bad=[this](){
      invalidate();
      if(state!=Result::TimedOut) state=Result::Rejected;
      return false;
    };
    if(!frame || size<13 || size!=size_t(frame[4])+10 ||
       be16(frame)!=0x9201 || be16(frame+2)!=0x2001 || frame[5] || frame[6] ||
       (frame[7]!=6 && frame[7]!=12) || frame[8] ||
       crc(frame,size-2)!=(frame[size-2]|(uint16_t(frame[size-1])<<8))) return bad();
    const auto reg=be16(frame+9);
    const bool sys=reg==0x3b02;
    if((!sys && reg!=0x3b03) || size!=13+(sys?sizeof room:sizeof zone)) return bad();
    const auto *body=frame+11;
    if(body[0]!=1 || body[1] || body[2]) return bad();
    Monitor check{};
    for(size_t i=0;i<size;++i) check.push(frame[i],now);
    check.gap(now);
    if(check.frames!=1 || check.discarded || check.rejected || check.badCrc) return bad();
    if(sys ? !check.room.valid : (!check.zone.valid || check.heat>=check.cool)) return bad();
    if(sys) {memcpy(room,body,sizeof room);roomTime={now,true};}
    else {memcpy(zone,body,sizeof zone);zoneTime={now,true};}
    if(state==Result::Pending) {
      // A transport ACK cannot confirm the change. Require a later full wall
      // snapshot from the affected register. Never commit the projected state.
      if(now!=started && sys==modeRequest) {
        auto v=actual();
        bool match=sys ? v.mode==expected.mode :
          (v.heat==expected.heat && v.cool==expected.cool && v.fan==expected.fan);
        state=match?Result::Confirmed:Result::Mismatch;
        if(!match) invalidate();
      }
    } else if(fresh(now)) state=Result::Ready;
    return true;
  }

  Result plan(uint32_t now,Policy p,ControlRequest r,Candidate &out) {
    out={};
    if(poll(now)==Result::Pending) return Result::Pending;
    if(!fresh(now)) return Result::Rejected;
    auto v=actual();
    auto target=project(v,p,r.cluster,r.attribute,r.value);
    if(!target.ok) return Result::Rejected;
    uint8_t flags=0;
    if(target.heat!=v.heat) flags|=4;
    if(target.cool!=v.cool) flags|=8;
#ifdef NORMAL_CONTROLS
    // A cool-only notification was ignored in Heat. Send the full target
    // pair used by the reference client, preserving the verified heat value.
    if(flags==8) flags=12;
#endif
    if(target.fan!=v.fan) flags|=1;
    if(target.mode!=v.mode) flags|=16;
    if(!flags) return Result::Unchanged;
    memcpy(out.zones,zone,sizeof zone);
    // Never reapply a cached hold countdown as part of another change.
    memset(out.zones+38,0,16);
    out.zones[0]=0; out.zones[2]=flags;
    out.zones[3]=target.fan;
    out.zones[12]=target.heat;
    out.zones[20]=target.cool;
    out.rows=1;
    modeRequest=flags==16;
    if(modeRequest) {
      memcpy(out.system,room,sizeof room);
      out.system[0]=0;out.system[2]=flags;
      out.system[22]=target.mode; // exclude the measured stage nibble
      out.rows=2;
    }
    expected=target;started=now;
    state=Result::Pending;
    return state;
  }
};
}
