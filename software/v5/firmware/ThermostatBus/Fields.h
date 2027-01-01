#pragma once
#include "WallRead.h"

namespace bus {
// Manual comparison only. Never answer accessory discovery or initiate writes.
template<bool direct> struct FieldReader {
  struct Query { uint16_t peer,row; uint8_t keep; const char *command; };
  static constexpr Query options[]={
#ifdef WALL_TABLE49
    {0x9301,0x4901,102,"!TABLE-4901-ONCE\n"}
#elif defined(WALL_REPORT)
    {0,0,0,nullptr}, {0x9301,0x3107,32,nullptr}, {0x9301,0x4903,96,nullptr}
#else
    {0x9301,0x4102,102,"!TEMP-4102-ONCE\n"},
    direct ? Query{0x9301,0x3107,32,"!ZONE-3107-ONCE\n"} : Query{0x9201,0x3b02,29,"!ROOM92-3B02-ONCE\n"},
    direct ? Query{0x9301,0x4903,96,"!PAIR-4903-ONCE\n"} : Query{0x9201,0x3b03,28,"!SETS92-3B03-ONCE\n"}
#endif
  };
  static constexpr int optionCount=sizeof(options)/sizeof(options[0]);
  uint32_t lastChar=0, started=0, empty=0;
  unsigned used=0, active=0;
  bool conflict=false, fault=false;
  Outcome outcome=Outcome::Idle;
  uint8_t data[102]={}, length=0, kept=0;
  char command[24]={};
  size_t at=0;
#ifndef WALL_REPORT
  int consume(char c,uint32_t t) {
    if(c=='!' || t-lastChar>250) at=0;
    lastChar=t;
    if((!at && c!='!') || !c || at>=sizeof(command)-1) { at=0; return -1; }
    command[at++]=c;
    if(c!='\n') return -1;
    command[at]=0; at=0;
    for(int i=0;i<optionCount;i++) if(!strcmp(command,options[i].command)) return i;
    return -1;
  }
#endif
  bool ready(const Monitor &m,uint32_t t) const {
#ifdef WALL_GAP49
    // The USB one-shot scheduler separately requires a clean BusWindow.
    return !fault && !conflict && !used && m.wall && m.indoor && !m.samSource &&
      !m.samTarget && m.obs.demandTime.fresh(t) && m.obs.feedbackTime.fresh(t);
#else
    return !fault && !conflict && t>=60000 && (!used || t-started>=20000) &&
      outcome!=Outcome::Waiting && m.wall && m.indoor && !m.discarded &&
      m.rejected==empty && m.obs.demandTime.fresh(t) && m.obs.feedbackTime.fresh(t) &&
      WallRead::idleTelemetry(m,t);
#endif
  }
  bool start(int i,const Monitor &m,uint32_t silence,uint32_t t,WallRead::Packet &out) {
    memset(out,0,sizeof(out));
#ifdef WALL_REPORT
    if(!direct || (i!=1 && i!=2)) return false;
#endif
    if(i<0 || i>=optionCount || (used&(1u<<i)) || !ready(m,t) || silence<WallRead::quietMs) return false;
    active=unsigned(i); used|=1u<<active; started=t;
    const Query &q=options[active];
    const uint8_t header[]={0x20,1,uint8_t(q.peer>>8),1,3,0,0,0x0b,0,uint8_t(q.row>>8),uint8_t(q.row)};
    memcpy(out,header,sizeof(header));
    uint16_t sum=crc(out,sizeof(header));
    out[11]=uint8_t(sum); out[12]=uint8_t(sum>>8);
    length=kept=0;
    memset(data,0,sizeof(data));
    outcome=Outcome::Waiting;
    return true;
  }
  void tick(uint32_t t) {
    if(outcome==Outcome::Waiting && t-started>=WallRead::deadlineMs) {
      outcome=Outcome::Timeout; fault=true;
    }
  }
  void observe(const uint8_t *p,uint32_t t) {
    tick(t);
    uint16_t dst=be16(p), src=be16(p+2);
    if(!Monitor::sam(src) && !Monitor::sam(dst)) return;
    const Query &q=options[active];
    if(outcome!=Outcome::Waiting || src!=0x2001 || dst!=q.peer || p[5] || p[6]) {
      conflict=true; return;
    }
    if(p[7]==0x15) { outcome=Outcome::Refused; fault=true; return; }
    if(p[7]!=6 || p[4]<3 || p[8] || be16(p+9)!=q.row) { conflict=true; return; }
    length=p[4]-3;
#ifdef WALL_TABLE49
    if(!length || length>q.keep) { outcome=Outcome::Invalid; fault=true; return; }
    kept=length;
    memcpy(data,p+11,kept);
    outcome=Outcome::Received;
#else
    const unsigned expected=direct ? (active==0?85:q.keep) : (active==2?150:q.keep);
    if(!length || ((!direct && active==0)?length>q.keep:length!=expected)) {
      outcome=Outcome::Invalid; fault=true; return;
    }
    kept=length<q.keep?length:q.keep;
    memcpy(data,p+11,kept);
    outcome=Outcome::Received;
    // Permit the next *different* request after a known empty SAM prefix only.
    // The observer still rejects these values and never publishes a zero.
    if(!direct && active) {
      for(unsigned i=0;i<kept;++i) if(data[i]) return;
      ++empty;
    }
#endif
  }
};
using Fields=FieldReader<false>;
using DirectFields=FieldReader<true>;

// Temperature in hundredths of a degree F, -1 when absent. Decode only
// validated replies, with lengths checked before visiting these offsets.
inline int fahrenheit100(const uint8_t *p) {
  uint32_t bits=(uint32_t(be16(p))<<16)|be16(p+2);
  float f;
  static_assert(sizeof(f)==sizeof(bits));
  memcpy(&f,&bits,sizeof(f));
  return f>=32 && f<=120 ? int(f*100+0.5f) : -1;
}
struct DirectSamples {
  struct Point {
    Stamp stamp;
    int value=-1;
    void set(int v,uint32_t t) { value=v; stamp={t,v>=0}; }
  } temp,zone,lower,upper;
  void accept(const DirectFields &f,uint32_t t) {
    if(f.outcome!=Outcome::Received || f.conflict || f.fault) return;
    if(f.active==0 && f.kept==85) temp.set(fahrenheit100(f.data+10),t);
    if(f.active==1 && f.kept==32) zone.set(fahrenheit100(f.data),t);
    if(f.active==2 && f.kept==96) {
      int a=fahrenheit100(f.data), b=fahrenheit100(f.data+64);
      bool ok=a>=0 && b>a;
      lower.set(ok?a:-1,t); upper.set(ok?b:-1,t);
    }
  }
};
}
