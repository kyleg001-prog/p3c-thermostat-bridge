#pragma once
#include <stdint.h>

namespace bus {
// Installer discovery is request/response only. Never schedule a probe or
// retain a packet. Confirmation comes from normal wall traffic after search.
struct SamSetup {
  enum Mode : uint8_t { Pending, Registered, Cancelled };
  enum Reason : uint8_t { None, NoProbe, NoLink, Conflict, Inhibited, Warmup,
    BusDamage, NoGap, WrongSource, WrongQuery, NoStatus, ReplyLost, Faulted, Count };
  static const char *name(unsigned r) {
    static const char *const label[]={"none","no-identity-query","hub-unconfirmed",
      "address-in-use","inhibited","bus-warming","rx-damage","no-clean-gap",
      "unexpected-source","unexpected-query","no-wall-status","reply-lost","fault"};
    static_assert(sizeof(label)/sizeof(label[0])==Count,"reason table");
    return r<Count?label[r]:"invalid";
  }
  Mode mode=Pending;
  Reason last=None;
  // Last directed discovery candidate. Diagnostic only, never authorization.
  uint16_t source=0;
  unsigned requests=0,accepted=0,searches=0,echoes=0;
  uint32_t lastEcho=0, lastInstall=0;
  bool live=false, sawProbe=false, seenSearch=false;
  void search(uint32_t t) {
    if(!seenSearch || t-lastInstall>=180000u){
      ++searches;sawProbe=false;seenSearch=true;
    }
    lastInstall=t;
    echoes=0;
    live=false;
  }
  void status(uint32_t t) {
    if(live)return;
    if(echoes && t-lastEcho<1000u)return;
    if(!echoes || t-lastEcho>=25000u)echoes=1;
    else ++echoes;
    lastEcho=t;
    if(echoes==2){
      live=true;
      if(mode==Pending)mode=Registered;
    }
  }
};
}
