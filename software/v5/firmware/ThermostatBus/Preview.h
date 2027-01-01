#pragma once
#include "Bus.h"

namespace bus {
// Preview one Zigbee attribute write. No frame construction, queuing,
// optimistic updates, equipment commands or implicit choice of fan speed.
struct Policy {
  bool confirmedWholeF=false;
  int minHeat=0, maxHeat=0, minCool=0, maxCool=0, gapF=0;
};
struct Preview {
  bool ok=false;
  int heat=0, cool=0, mode=0, fan=0;
};
inline int centiC(int f) {
  int n=(f-32)*500;
  return (n+(n>=0?4:-4))/9;
}
inline Preview project(Preview m, Policy p,int cluster,int attr,int value) {
  if (!m.ok || !p.confirmedWholeF || p.gapF<1 || p.gapF>100 ||
      p.minHeat<1 || p.maxHeat>254 || p.minCool<1 || p.maxCool>254 ||
      m.heat<p.minHeat || m.heat>p.maxHeat || m.cool<p.minCool ||
      m.cool>p.maxCool || m.cool-m.heat<p.gapF) return {};
  Preview result={true,m.heat,m.cool,m.mode,m.fan};
  if(cluster==0x201 && (attr==0x12 || attr==0x11)) {
    if(value < -27315 || value > 32767) return {};
    int f=(value*9+16000+250)/500;
    if(attr==0x12) {
      result.heat=f;
      if(result.cool<f+p.gapF) result.cool=f+p.gapF;
    } else {
      result.cool=f;
      if(result.heat>f-p.gapF) result.heat=f-p.gapF;
    }
    if(result.heat<p.minHeat || result.heat>p.maxHeat ||
       result.cool<p.minCool || result.cool>p.maxCool) return {};
  } else if(cluster==0x201 && attr==0x1c) {
    switch(value) {
      case 0: result.mode=5; break;
      case 1: result.mode=2; break;
      case 3: result.mode=1; break;
      case 4: result.mode=0; break;
      default: return {};
    }
  } else if(cluster==0x202 && attr==0) {
    if(value==5) result.fan=0;
    else if(value>=1 && value<=3) result.fan=value;
    else return {};
  } else return {};
  return result;
}
inline Preview preview(const Monitor &m, uint32_t now, Policy p,
                       int cluster,int attr,int value) {
  if (!m.pairedRows(now) || !Monitor::sam(m.roomPeer) || m.obs.roomUnit!=0) return {};
  return project({true,m.heat,m.cool,m.mode,m.fan},p,cluster,attr,value);
}
}
