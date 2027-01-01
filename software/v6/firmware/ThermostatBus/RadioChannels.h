#pragma once
#include <stdint.h>

// Scan the 2.4 GHz Zigbee band. Network steering chooses the coordinator;
// saved membership always takes the separate rejoin path.
namespace bridge_radio {
constexpr uint32_t mask=0x07fff800u;
constexpr bool valid(unsigned channel) {
  return channel<32 && (mask & (uint32_t(1)<<channel))!=0;
}
}
