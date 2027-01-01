#pragma once
#include "Bus.h"

// Transport-free diagnostic. Nothing here touches a UART. The listening
// sketch does not include this header. One object handles exactly ONE read.
namespace bus {
template<bool targets> class ReadTrigger {
 public:
  bool consume(char c, uint32_t now) {
    static constexpr const char *command=targets?"!SETS-3B03-ONCE\n":"!ROOM-3B02-ONCE\n";
    if(c=='!' || uint32_t(now-last)>250) at=0;
    last=now;
    if(c!=command[at]) {at=0; return false;}
    if(command[++at]) return false;
    at=0;
    return true;
  }
 private:
  size_t at=0;
  uint32_t last=0;
};
using RoomTrigger=ReadTrigger<false>;
using TargetsTrigger=ReadTrigger<true>;
enum class WallRow : uint16_t { Room=0x3b02, Targets=0x3b03 };
enum class Outcome { Idle, Blocked, Waiting, Received, Refused, Invalid, Timeout };
struct Reading {
  int room=-1, heat=-1, cool=-1, metric=-1;
  Stamp stamp;
};

class WallRead {
 public:
  static constexpr uint32_t deadlineMs=600;
  static constexpr uint32_t quietMs=50;
  static bool idleEquipment(const Monitor &m,uint32_t now) {
    return !m.diagInUse && !m.rejected && idleTelemetry(m,now);
  }
  static bool idleTelemetry(const Monitor &m,uint32_t now) {
    // Only after recent, repeated exchanges in both directions. A missing
    // value must never act like a reported zero.
    if(m.badCrc || m.demandFrames<3 ||
       !m.rpm.fresh(now) || m.rpmValue || !m.flow.fresh(now) || m.flowValue ||
       uint32_t(now-m.rpm.time)>15000 || uint32_t(now-m.flow.time)>20000)
      return false;
    for(Key k:{Stage,Request,HeatByte,CoolByte,BlowerState}) {
      const auto &s=m.obs.samples[k];
      if(!s.stamp.fresh(now) || s.value || uint32_t(now-s.stamp.time)>20000) return false;
    }
    return true;
  }
  using Packet = uint8_t[13];
  Outcome state() const { return result; }
  uint8_t exception() const { return code; }
  const uint8_t *roomEvidence() const {
    return (result==Outcome::Received || result==Outcome::Invalid) &&
           row==uint16_t(WallRow::Room) && rx.last.len==Monitor::roomSize+3
           ? rx.roomAck : nullptr;
  }
  const uint8_t *targetEvidence() const {
    return (result==Outcome::Received || result==Outcome::Invalid) &&
           row==uint16_t(WallRow::Targets) && rx.last.len==153
           ? rx.targetAck : nullptr;
  }
  Reading reading(uint32_t now) const {
    return result==Outcome::Received && value.stamp.fresh(now) ? value : Reading{};
  }
  // A failed preflight consumes this attempt too. The caller must positively
  // establish the quiet interval. No retry, scanning or arbitrary registers.
  bool start(WallRow which, const Monitor &traffic, uint32_t silentMs,
             uint32_t now, Packet &packet) {
    memset(packet,0,sizeof(packet));
    if(result!=Outcome::Idle) return false;
    result=Outcome::Blocked;
    if((which!=WallRow::Room && which!=WallRow::Targets) ||
       !traffic.wall || !traffic.indoor || traffic.diagInUse ||
       !traffic.obs.demandTime.fresh(now) || !traffic.obs.feedbackTime.fresh(now) ||
       silentMs<quietMs) return false;
    row=uint16_t(which);
    const uint8_t header[]={0x20,1,0x93,1,3,0,0,0x0b,0,0x3b,uint8_t(row)};
    memcpy(packet,header,sizeof(header));
    uint16_t sum=crc(packet,sizeof(header));
    packet[11]=uint8_t(sum);
    packet[12]=uint8_t(sum>>8);
    started=now;
    result=Outcome::Waiting;
    return true;
  }
  void tick(uint32_t now) {
    if(result==Outcome::Waiting && uint32_t(now-started)>=deadlineMs)
      result=Outcome::Timeout;
  }
  void push(uint8_t byte,uint32_t now) {
    tick(now);
    if(result!=Outcome::Waiting) return;
    auto count=rx.frames;
    rx.push(byte,now);
    if(rx.frames!=count) inspect(now);
  }
  void gap(uint32_t now) {
    tick(now);
    if(result!=Outcome::Waiting) return;
    auto count=rx.frames;
    rx.gap(now);
    if(rx.frames!=count) inspect(now);
  }
 private:
  Monitor rx{};  // fresh parser prevents a prior response satisfying this read
  Reading value{};
  Outcome result=Outcome::Idle;
  uint32_t started=0;
  uint16_t row=0;
  uint8_t code=0;
  void inspect(uint32_t now) {
    const auto &h=rx.last;
    if(!h.standard || h.src!=0x2001 || h.dst!=0x9301) return;
    if(h.fn==0x15 && h.len==1) { code=h.error; result=Outcome::Refused; return; }
    if(h.fn!=6 || h.reg!=row) return;
    if(row==uint16_t(WallRow::Room) && rx.room.fresh(now)) {
      value.room=rx.temp;
      value.metric=rx.obs.roomUnit;
    } else if(row==uint16_t(WallRow::Targets) && rx.zone.fresh(now)) {
      value.heat=rx.heat;
      value.cool=rx.cool;
      value.metric=rx.obs.targetUnit;
    } else { result=Outcome::Invalid; return; }
    value.stamp={now,true};
    result=Outcome::Received;
  }
};
}
