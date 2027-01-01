#pragma once
#include <stdint.h>

// Called only under the Zigbee stack lock. This policy never requests a
// pairing or sends a thermostat command.
struct ReportRecovery {
  unsigned misses=0, repairs=0;
  bool pending=false, refresh=false, refreshed=false;
  uint32_t submitted=0, refreshTime=0;
  bool canSend(uint32_t now) const {
    if(pending && now-submitted<12000u) return false;
    return now-submitted>=(misses>=5?7500u:1300u);
  }
  void sent(uint32_t now) { pending=true; submitted=now; }
  bool consumeRefresh(uint32_t now) {
    if(!refresh || (refreshed && now-refreshTime<20000u)) return false;
    refresh=false; refreshed=true; refreshTime=now;
    return true;
  }
  uint32_t last=0;
  void result(bool delivered) {
    pending=false;
    if(delivered) misses=0;
    else if(misses<5) ++misses;
  }
  bool due(uint32_t now) const {
    return misses>=5 && now-last>=(repairs>=2?3600000u:60000u);
  }
  void announced(uint32_t now,bool repair) {
    if(now-last>=3600000u) repairs=0;
    if(repair) ++repairs;
    last=now;
    misses=0;
  }
};
