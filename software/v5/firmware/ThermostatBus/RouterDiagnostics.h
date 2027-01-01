#pragma once
#include <stdint.h>
#include <stdio.h>
#include "Bridge.h"

namespace bus {
// Timestamps measure software service, not edges on the wire. A zero-sized
// batch means the parser released a buffered frame during the gap flush.
struct RouterTiming {
  struct Batch {
    uint32_t pass=0, interval=0;
    unsigned bytes=0, offset=0;
  } current, query, first, following;
  uint32_t previous=0, queryAt=0, maxInterval=0, delta=0, maxReply=0;
  unsigned overlaps=0, together=0, sent=0;
  bool pending=false;
  void begin(uint32_t us,unsigned bytes){
    const uint32_t dt=current.pass ? us-previous : 0;
    previous=us;current={current.pass+1,dt,bytes,0};
    if(dt>maxInterval)maxInterval=dt;
  }
  void observe(Bridge &b,const uint8_t *p,uint32_t ms,uint32_t us){
    const auto before=b.statusQueries;
    const bool watching=pending && b.answer.n && be16(b.answer.b+9)==0x030d;
    b.observe(p,ms);
    if(watching && !b.answer.n && b.fault==Bridge::Interference &&
       b.interference==Bridge::FrameBeforeReply && b.droppedRow==0x030d){
      first=query;following=current;delta=us-queryAt;++overlaps;
      if(first.pass==following.pass)++together;
    }
    pending=b.answer.n && before!=b.statusQueries && b.answer.b[7]==6 &&
      be16(b.answer.b+9)==0x030d;
    if(pending){query=current;queryAt=us;}
  }
  void dispatch(const Packet &p,uint32_t us){
    if(pending && p.n==20 && p.b[7]==6 && be16(p.b+9)==0x030d){
      ++sent;
      if(us-queryAt>maxReply)maxReply=us-queryAt;
    }
    pending=false;
  }
};

// One bounded snapshot. Never wait for the host to make USB buffer space.
struct StatusQueue {
#ifdef DEVKIT_TRACE_RX
  char data[4608+2048+2048+1536]{};
#else
  char data[4608]{};
#endif
  size_t pos=0,used=0;
  unsigned overflows=0;
  bool overflow=false;
  void reset(){pos=used=0;overflow=false;}
  void printf(const char *s){printf("%s",s);}
  template<typename... Args> void printf(const char *fmt,Args... args){
    if(overflow)return;
    int n=snprintf(data+used,sizeof(data)-used,fmt,args...);
    if(n<0 || size_t(n)>=sizeof(data)-used){overflow=true;++overflows;return;}
    used+=size_t(n);
  }
  void println(const char *s){printf("%s\r\n",s);}
  template<typename Port> void drain(Port &port){
    if(overflow || pos>=used)return;
    size_t n=used-pos;
    if(n>64)n=64;
    if(port.availableForWrite()>=int(n))pos+=port.write((const uint8_t*)data+pos,n);
  }
};
}
