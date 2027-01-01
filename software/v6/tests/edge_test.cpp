#define NORMAL_CONTROLS
#include "../firmware/ThermostatBus/EdgeDiagnostics.h"
#include <cassert>
#include <cstring>
using namespace bus;
int main() {
  Monitor m;
  Bridge b;
  constexpr uint32_t t=0x12345678;
  using namespace edge_diag;
  assert(status(b,30,true,false,false)==Starting);
  assert(status(b,t,true,false,false)==Stale);
  for(int n:{29,150}) {
    uint8_t p[163]={0x92,1,0x20,1,uint8_t(n+3),0,0,6,0,0x3b,uint8_t(n==29?2:3),1};
    if(n==29){p[14]=68;p[22]=36;}
    else {p[23]=70;p[31]=78;p[49]=4;p[50]=5;}
    auto sum=crc(p,n+11);p[n+11]=uint8_t(sum);p[n+12]=uint8_t(sum>>8);
    assert(b.plan.ingest(p,n+13,t));
  }
  assert(status(b,t,true,true,false)==Paused);
  assert(status(b,t,true,false,true)==Recovering);
  assert(status(b,t,false,false,false)==Fault);
  assert(!strcmp(encode(m,0,Starting).text,"B10000000080008000FFFFFFFFF0"));
  b.profile=Bridge::Accessory;b.identified=true;b.gap.warming=false;
  b.statusReply={t,true};
  assert(status(b,t,true,false,false)==Online);
  assert(status(b,t+25000,true,false,false)==Stale);
  uint8_t temps[]={1,0x11,0xff,0xe0,1,0x14,6,0x80};
  uint8_t feedback[]={2,0,0,0,1,0xd5};
  m.obs.equipment(0x4001,0x2001,6,0x0302,temps,8,t);
  m.obs.equipment(0x4001,0x2001,6,0x0316,feedback,6,t);
  m.flow={t,true};m.rpm={t,true};m.rpmValue=689;m.flowValue=469;
  auto v=encode(m,t,status(b,t,true,false,false));
  assert(v.length==28 && strlen(v.text)==28);
  assert(!strcmp(v.text,"B112345678FFE0068002B101D521"));
  // Feed the actual embedded encoding to the optional driver's test harness.
  puts(v.text);
  auto old=encode(m,t+20000,Stale);
  assert(!strcmp(old.text+10,"FFE00680FFFFFFFFF5"));
  assert(!strcmp(encode(m,t+90000,Stale).text+10,"80008000FFFFFFFFF5"));
  m.rpmValue=0;m.flowValue=0;
  assert(!strcmp(encode(m,t,Recovering).text+18,"0000000022"));
  b.fault=Bridge::Timeout;
  assert(status(b,t,true,false,false)==Fault);
  m.obs.set(Outdoor,-1,t);
  assert(temperature(m.obs.samples[Outdoor],t)==0x8000);
  m.obs.set(Outdoor,-640,0xfffffffe);
  assert(temperature(m.obs.samples[Outdoor],4)==uint16_t(-640));
}
