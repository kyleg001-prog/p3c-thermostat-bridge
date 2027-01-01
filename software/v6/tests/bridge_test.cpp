#include "../firmware/ThermostatBus/Bridge.h"
#include <cassert>
#include <cstdio>
using namespace bus;
constexpr Policy limits{true,55,80,60,85,4};
struct Rig {
  Bridge b;
  Monitor m;
  uint32_t t=61000;
  Packet out;
  void rx(int src,int dst,int fn,int reg,int n=0,int heat=70,int cool=78,int mode=0,int fan=0){
    uint8_t p[163]={uint8_t(dst>>8),1,uint8_t(src>>8),1,uint8_t(n+3),0,0,uint8_t(fn),0,uint8_t(reg>>8),uint8_t(reg)};
    if(n<0)p[4]=1;
    if(n==29){p[11]=1;p[14]=68;p[22]=36;p[33]=mode;}
    if(n==150){p[11]=1;p[14]=fan;p[23]=heat;p[31]=cool;p[49]=4;p[50]=5;}
    if(n==32){p[11]=0x42;p[12]=0x88;}
    if(n==96){p[11]=0x42;p[12]=0x8c;p[75]=0x42;p[76]=0x9c;}
    size_t len=p[4]+10;
    auto c=crc(p,len-2);p[len-2]=c;p[len-1]=c>>8;
    for(size_t i=0;i<len;i++)m.push(p[i],t);
    assert(crc(p,len)==0 && !m.partial());
    b.observe(p,t);
  }
  void gap(){
    rx(0x2001,0x4001,11,0x0316);
    t+=10;rx(0x4001,0x2001,6,0x0316,12);
    t+=81;b.tick(m,t,true);
  }
  Rig(){
    for(int i=0;i<3;i++){rx(0x2001,0x4001,12,0x0305,12);gap();}
    assert(!take());
  }
  bool take(){
    bool yes=b.take(m,t,81,out);
    if(yes)assert(out.n && crc(out.b,out.n)==0 && be16(out.b)==0x2001);
    return yes;
  }
  void ack(){t+=24;rx(0x2001,0x9201,6,0,-1);}
  void push(int reg,int n){t+=10;rx(0x2001,0x9201,12,reg,n);t+=4;
    assert(b.take(m,t,4,out) && out.b[7]==6 && crc(out.b,out.n)==0);}
  void setup(){
    assert(b.start(Bridge::Accessory,m,t));
    assert(!take());
    rx(0x2001,0x9201,11,0x0104);
    assert(!b.take(m,t,0,out));t+=4;assert(b.take(m,t,4,out));
    assert(out.n==133 && out.b[7]==6 && b.identified);
    assert(!b.allow(t,limits));
    push(0x3b02,29);push(0x3b03,150);
    assert(b.eligible(t));
  }
};
#if defined(NORMAL_CONTROLS)
// normal_test.cpp provides the entry point.
#elif defined(SUPERVISED_HEAT_TEST)
static void collect(Rig &q,int heat){
  for(int i=0;i<4;i++){
    q.t+=8500;
    q.rx(0x2001,0x9201,11,0x030d);q.t+=4;
    assert(q.b.take(q.m,q.t,4,q.out));
    q.rx(0x2001,0x4001,12,0x0305,12);q.gap();
    int reg=i%2?0x3b03:0x3b02;
    assert(q.take() && be16(q.out.b+9)==reg);
    q.t+=44;q.rx(0x2001,0x9201,6,reg,i%2?150:29,heat,78);
    assert(!q.b.fault && !q.b.eligible(q.t));
    if(i<3)assert(!q.b.testReady(q.t));
  }
}
int main(){
  Rig q;
  assert(q.b.start(Bridge::Accessory,q.m,q.t));
  q.rx(0x2001,0x9201,11,0x0104);q.t+=4;assert(q.b.take(q.m,q.t,4,q.out));
  for(int f:{69,70}){
    collect(q,139-f);
    assert(q.b.testReady(q.t)==f && !q.b.allow(q.t,limits) && !q.b.allowTest(q.t,139-f));
    assert(!q.b.testReady(q.t+25000));
    auto bad=q;bad.b.identified=false;assert(!bad.b.allowTest(q.t,f));
    bad=q;bad.b.statusReply={};assert(!bad.b.allowTest(q.t,f));
    bad=q;bad.b.installing=true;assert(!bad.b.allowTest(q.t,f));
    ControlRequest reject[]={{0x202,0,1},{0x201,0x11,centiC(78)},{0x201,0x1c,1},
      {0x201,0x12,centiC(75)},{0x201,0x12,centiC(139-f)}};
    for(auto r:reject){
      bad=q;assert(bad.b.allowTest(q.t,f) && !bad.b.queue(q.t,r) && !bad.b.armed);
    }
    ControlRequest r={0x201,0x12,centiC(f)};
    assert(q.b.allowTest(q.t,f) && q.b.queue(q.t,r) && !q.b.queue(q.t,r));
    bad=q;bad.b.statusReply={};bad.gap();assert(!bad.take());
    q.gap();assert(q.take() && q.out.n==163 && q.out.b[7]==12 && q.out.b[13]==4 &&
                   q.out.b[23]==f && q.out.b[31]==78);
    q.ack();assert(q.b.writes==q.b.verified+1);
    q.t+=3000;q.gap();assert(!q.take());
    q.t+=3100;q.gap();assert(q.take() && q.out.b[7]==11);
    bad=q;bad.t+=44;bad.rx(0x2001,0x9201,6,0x3b03,150,139-f);
    assert(bad.b.fault==Bridge::Diverged && !bad.take());
    q.t+=44;q.rx(0x2001,0x9201,6,0x3b03,150,f);
    assert(!q.b.fault && q.b.verified==q.b.writes && !q.b.testReady(q.t));
  }
  collect(q,70);assert(q.b.writes==2 && !q.b.testReady(q.t));
  puts("PASS isolated heat trial, refusal paths, readback and restoration");
}
#else
int main(){
  Packet p;
  uint8_t invalid[150]={};
  assert(!p.make(0x4001,0x9201,12,0x0305,invalid,12));
  assert(!p.make(0x2001,0x9201,12,0x4903,invalid,96));
  assert(!p.make(0x2001,0x9201,12,0x3b03,invalid,150));
  assert(!p.make(0x2001,0x9301,11,0x4901));
  assert(p.make(0x2001,0x9301,11,0x4903));
  Echo e;e.expect(p,20);
  for(size_t i=0;i<p.n;++i)assert(e.feed(p.b[i],25)==Echo::Absorb);
  assert(e.feed(0,26)==Echo::Forward);
  e.expect(p,40);assert(e.feed(0,42)==Echo::Collision);
  e.expect(p,80);assert(e.missed(181));
  Rig a;
  assert(a.b.start(Bridge::Telemetry,a.m,a.t));
  assert(a.take() && a.out.b[7]==11 && a.out.b[10]==7);
  auto fail=a;
  fail.b.tick(fail.m,fail.t+600,true);
  assert(fail.b.fault==Bridge::Timeout && !fail.take());
  a.t+=25;a.rx(0x2001,0x9301,6,0x3107,32);assert(a.b.direct.zone.value==6800);
  a.gap();assert(!a.take());
  a.t+=25000;a.rx(0x2001,0x4001,12,0x0305,12);a.gap();
  assert(a.take() && be16(a.out.b+9)==0x4903);
  a.t+=35;a.rx(0x2001,0x9301,6,0x4903,96);
  assert(a.b.direct.lower.value==7000 && a.b.direct.upper.value==7800);
  assert(!a.b.allow(a.t,limits) && !a.b.writes);
  Rig scan;
  assert(scan.b.start(Bridge::Accessory,scan.m,scan.t));
  scan.rx(0x1f01,0x9301,11,0x0104);
  assert(!scan.b.fault && !scan.b.identified && !scan.b.answer.n && !scan.take());
  auto conflict=scan;
  conflict.rx(0x9301,0x1f01,6,0x0104,120);
  assert(conflict.b.fault==Bridge::AddressBusy && !conflict.take());
  scan.rx(0x1f01,0x9201,11,0x0104);
  scan.t+=4;
  assert(scan.b.take(scan.m,scan.t,4,scan.out) && be16(scan.out.b)==0x1f01 &&
         scan.b.identified && !scan.b.eligible(scan.t) && !scan.b.writes);
  // Discovery and valid poll responses alone can populate the display.
  // Keep writes locked until the wall also sends a current full snapshot.
  Rig pollOnly;
  assert(pollOnly.b.start(Bridge::Accessory,pollOnly.m,pollOnly.t));
  pollOnly.rx(0x2001,0x9201,11,0x0104);
  pollOnly.t+=4;
  assert(pollOnly.b.take(pollOnly.m,pollOnly.t,4,pollOnly.out));
  for(int i=0;i<6;++i){
    pollOnly.t+=8500;
    pollOnly.rx(0x2001,0x4001,12,0x0305,12);
    pollOnly.gap();
    int reg=i%2?0x3b03:0x3b02;
    assert(pollOnly.take() && be16(pollOnly.out.b+9)==reg);
    pollOnly.t+=50;
    pollOnly.rx(0x2001,0x9201,6,reg,i%2?150:29,67,78);
    assert(!pollOnly.b.fault && !pollOnly.b.allow(pollOnly.t,limits));
  }
  auto sample=pollOnly.b.current(pollOnly.t);
  assert(sample.ok && sample.heat==67 && sample.cool==78 && !pollOnly.b.writes);
  pollOnly.push(0x3b03,150);
  assert(pollOnly.b.eligible(pollOnly.t) && pollOnly.b.current(pollOnly.t).heat==70);
  Rig resume;
  assert(resume.b.start(Bridge::Accessory,resume.m,resume.t));
  for(int i=0;i<2;++i){
    resume.t+=3000;
    resume.rx(0x2001,0x9201,11,0x030d);
    resume.t+=4;
    assert(resume.b.take(resume.m,resume.t,4,resume.out));
    resume.gap();
    assert(resume.take()==(i==1));
  }
  assert(resume.b.statusQueries==2 && resume.b.pending==0x3b02);
  resume.t+=40;resume.rx(0x2001,0x9201,6,0x3b02,29);
  resume.push(0x3b03,150);
  assert(resume.b.wallPushes==1 && !resume.b.identified && !resume.b.allow(resume.t,limits));
  assert(!resume.b.canPoll(resume.t+90001));
  Rig s;s.setup();
  auto bad=s;bad.rx(0x9201,0x2001,11,0x3b02);
  assert(bad.b.fault==Bridge::AddressBusy && !bad.take());
  bad=s;assert(bad.b.allow(bad.t,limits));
  bad.b.tick(bad.m,bad.t+60001,true);assert(!bad.b.armed);
  bad=s;bad.b.allow(bad.t,limits);bad.b.queue(bad.t,{0x202,0,1});
  bad.b.tick(bad.m,bad.t+10,false);assert(bad.b.fault==Bridge::RadioLost);
  bad=s;bad.b.allow(bad.t,limits);bad.b.queue(bad.t,{0x202,0,1});
  ++bad.m.badCrc;bad.b.tick(bad.m,bad.t,true);assert(!bad.take() && bad.b.fault==Bridge::Interference);
  bad=s;bad.b.allow(bad.t,limits);bad.b.queue(bad.t,{0x202,0,1});
  bad.b.tick(bad.m,bad.t+5000,true);assert(!bad.take());
  for(int k=0;k<4;++k){
    Rig q=s;
    ControlRequest r[]={{0x201,0x12,centiC(76)},{0x201,0x11,centiC(77)},{0x202,0,3},{0x201,0x1c,1}};
    assert(!q.b.queue(q.t,r[k]) && q.b.allow(q.t,limits));
    assert(q.b.queue(q.t,r[k]) && !q.b.queue(q.t,r[k]));
    q.gap();assert(q.take() && q.out.n==163 && q.out.b[7]==12 && be16(q.out.b+9)==0x3b03);
    assert(!q.out.b[49] && !q.out.b[50]);
    assert(q.out.b[13]==(k==0?12:k==1?8:k==2?1:16));
    q.ack();assert(!q.b.verified);
    if(k==3){q.t+=600;q.gap();assert(q.take() && q.out.n==42 && q.out.b[33]==2);q.ack();}
    q.t+=2050;q.gap();assert(q.take() && q.out.b[7]==11);
    auto wrong=q;
    q.t+=40;q.rx(0x2001,0x9201,6,k==3?0x3b02:0x3b03,k==3?29:150,k==0?76:70,k==0?80:k==1?77:78,k==3?2:0,k==2?3:0);
    assert(q.b.verified==1 && !q.b.fault && !q.b.armed && !q.b.busy());
    wrong.t+=40;wrong.rx(0x2001,0x9201,6,k==3?0x3b02:0x3b03,k==3?29:150);
    assert(wrong.b.fault==Bridge::Diverged && !wrong.b.verified && !wrong.take());
  }
  puts("PASS telemetry, echo, accessory replies, heat/cool/fan/mode, fresh readback, lockouts");
}
#endif
