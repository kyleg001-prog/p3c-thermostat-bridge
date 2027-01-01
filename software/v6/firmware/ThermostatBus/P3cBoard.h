#pragma once
#include "RadioChannels.h"
#include <stdint.h>

namespace p3c {
// U1 pads 8, 9 and 27. JP2 separates TX_REQ from actual driver enable.
constexpr int tx=0, rx=1, request=2;
constexpr uint32_t flashBytes=8u*1024u*1024u;

// Only an explicitly uncommissioned board may steer, once per boot.
// An old installation whose Zigbee data disappeared must stay offline.
struct Commission {
  bool known=false, attempted=false;
  enum Decision { Stop, RetrySaved, Pair, Connected };
  Decision init(bool success,bool fresh,bool joined,unsigned channel) {
    if(fresh) {
      if(!success || known || attempted || joined) return Stop;
      attempted=true;
      return Pair;
    }
    if(!success || !joined)return RetrySaved;
    return bridge_radio::valid(channel)?Connected:Stop;
  }
  bool paired(bool success,bool fresh,bool joined,unsigned channel) const {
    return !known && attempted && success && !fresh && joined && bridge_radio::valid(channel);
  }
};
}
