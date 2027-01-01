#include "../firmware/ThermostatBus/PairingReset.h"
#include "../firmware/ThermostatBus/SamStore.h"
#include <cstdio>
using namespace p3c;
static void resetSeed(){
  step=failAt=0;
  db[0]={{"unrelated",42},{"sam4",1},{"sam_miss",2},{"member",1},{"setup40",1},{"paused",1},{"diag40",9},{"rst_used",1}};
  db[1]={{"mock",1}};
  db[0]["sam_src"]=0x2001;
}
int main(){
  using S=bus::SamSetup;
  db[0]={{"member",1},{"diag40",9}};db[1]={{"mock",1}};
  S original;SamStore n;
  assert(n.load(original) && original.mode==S::Pending && !original.live);
  assert(!n.due(original,0));
  original.last=S::Warmup;
  original.source=0x2001;
  assert(n.due(original,100) && n.save(original,100));
  original.last=S::NoStatus;
  assert(!n.due(original,102) && n.due(original,60100));
  assert(n.save(original,60100));
  S reboot;SamStore next;
  assert(next.load(reboot) && reboot.mode==S::Pending && reboot.last==S::NoStatus);
  assert(reboot.source==0x2001 && !reboot.live);
  reboot.status(5000);reboot.status(31000);assert(!reboot.live);
  reboot.status(33000);assert(reboot.live && reboot.mode==S::Registered);
  assert(next.due(reboot,33000) && next.save(reboot,33000));
  S after;SamStore check;
  assert(check.load(after) && after.mode==S::Registered && !after.live && !after.echoes);
  assert(db[1]["mock"]==1 && db[0]["member"]==1 && db[0]["diag40"]==9);
  after.mode=S::Cancelled;
  assert(check.save(after,40000));
  SamStore cancel; S cancelled;
  assert(cancel.load(cancelled) && cancelled.mode==S::Cancelled);
  db[0]["sam4"]=4;
  SamStore bad;S invalid;assert(!bad.load(invalid));
  db[0]["sam4"]=0;db[0]["sam_miss"]=S::Count;
  assert(!bad.load(invalid));
  for(int i=1;i<=4;i++){
    SamStore error;
    step=0;failAt=i;
    assert(!error.save(reboot,0) && error.failed && !error.due(reboot,5000));
  }
  puts("PASS r3 migration, retained pairing, saved miss, no live proof restored, cancel, invalid state and failed saves");
  resetSeed();
  assert(finishPairingReset()==ResetResult::None && !db[1].empty());
  db[0]["pair_reset"]=2;
  assert(finishPairingReset()==ResetResult::Failed && !db[1].empty());
  for(int i=1;i<=17;i++){
    resetSeed();
    assert(requestPairingReset());
    step=0;failAt=i;
    assert(finishPairingReset()==ResetResult::Failed);
    assert(db[0]["pair_reset"]==1);
    step=failAt=0;
    assert(finishPairingReset()==ResetResult::Complete);
    assert(db[1].empty() && db[0].size()==1);
    assert(db[0]["unrelated"]==42);
    db[1]["second"]=1;
    assert(finishPairingReset()==ResetResult::None && db[1]["second"]);
  }
  puts("PASS reset storage, interrupted steps, invalid marker, unrelated keys retained, no second erase");
}
