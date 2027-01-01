#pragma once
#include <atomic>
#include "ControlPlan.h"
namespace bus {
// Diagnostic metadata only. No packet data or replay path.
struct ControlTrace {
  struct Entry { uint32_t at; ControlRequest request; const char *why; };
  static constexpr unsigned capacity=12;
  Entry entries[capacity]{};
  unsigned total=0;
  std::atomic<const char*> gate{"startup"};
#ifdef ARDUINO
  portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
  void lock(){portENTER_CRITICAL(&mux);}
  void unlock(){portEXIT_CRITICAL(&mux);}
#else
  void lock(){}
  void unlock(){}
#endif
  void record(uint32_t now,ControlRequest r,const char *why){
    lock();
    entries[total++%capacity]={now,r,why};
    unlock();
  }
  template<class Out> void print(Out &out){
    Entry snapshot[capacity];
    lock();
    const unsigned n=total;
    for(unsigned i=0;i<n && i<capacity;++i) snapshot[i]=entries[(n-1-i)%capacity];
    unlock();
    for(unsigned i=0;i<n && i<capacity;++i){
      const auto &e=snapshot[i];
      out.printf("block #%u at_ms:%u cluster:%04X attr:%04X value:%d reason:%s\n",
        n-i,unsigned(e.at),unsigned(e.request.cluster),unsigned(e.request.attribute),
        e.request.value,e.why);
    }
  }
};
inline ControlTrace blocks;
}
