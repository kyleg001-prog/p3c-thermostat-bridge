#pragma once
#include <stdint.h>
#include <initializer_list>
#include <stddef.h>
#include <string.h>

namespace bus {
inline uint16_t be16(const uint8_t *p) {
  return uint16_t((uint16_t(p[0]) << 8) | p[1]);
}
inline uint16_t crc(const uint8_t *p,size_t n) {
  uint16_t x=0;
  while(n--) {
    x ^= *p++;
    for(int b=0;b<8;++b) x=(x>>1)^((x&1)?0xa001:0);
  }
  return x;
}

// Bounded operational samples only. Values remain candidates until compared
// with the wall display. Mode is a setting, never an equipment running flag.
struct Stamp {
  uint32_t time=0;
  bool valid=false;
  bool fresh(uint32_t now) const { return valid && uint32_t(now-time)<90000; }
};
// All indices below start after the three-byte register prefix.
struct Sample {
  Stamp stamp;
  int value=0;
};
enum Key {Stage, Request, HeatByte, CoolByte, BlowerState, Outdoor, Supply,
          Zone1, RoomF16, RoomC16, HeatTarget, CoolTarget, Fan, Count};
constexpr const char *keys[Count]={"stage","fan_cmd_cfm","cmd0","cmd2","blower_flags",
  "outdoor_F16","supply_F16","zone1_F16","room_F16","room_C16","heat_target","cool_target","fan_setting"};
struct Change {uint32_t ms; Key key; int value; bool present;};
struct Observation {
  struct Row {uint16_t src,dst,reg; uint8_t fn,len; uint32_t hits;};
  Row rows[64]={};
  unsigned used=0;
  Sample samples[Count]={};
  static constexpr unsigned capacity=64;
  Change history[capacity]={};
  uint32_t changes=0, sensorRows=0, zoneRows=0;
  uint8_t demand[16]={}, feedback[16]={}, sensors[24]={};
  uint8_t nd=0,nf=0,ns=0;
  Stamp demandTime,feedbackTime,sensorTime;
  int roomUnit=-1, targetUnit=-1;
  void set(Key k,int v,uint32_t t,bool present=true) {
    Sample &s=samples[k];
    if(s.stamp.valid!=present || (present && (s.value!=v || !s.stamp.fresh(t))))
      history[changes++%capacity]={t,k,v,present};
    s={ {t,present},v };
  }
  void expire(uint32_t t) {
    for(int k=0;k<Count;k++) if(samples[k].stamp.valid && !samples[k].stamp.fresh(t))
      set(Key(k),0,t,false);
    for(Stamp *s : {&demandTime,&feedbackTime,&sensorTime}) if(!s->fresh(t)) s->valid=false;
  }
  template<size_t N>
  static uint8_t copy(uint8_t (&dest)[N],const uint8_t *r,size_t n) {
    if(n>N) n=N;
    memcpy(dest,r,n);
    return uint8_t(n);
  }
  void equipment(uint16_t src,uint16_t dst,uint8_t fn,uint16_t row,
                 const uint8_t *r,int n,uint32_t t) {
    if(fn==6 || fn==12) {
      unsigned i=0;
      for(;i<used;i++) if(rows[i].src==src && rows[i].dst==dst &&
        rows[i].reg==row && rows[i].fn==fn && rows[i].len==n) break;
      if(i<used) ++rows[i].hits;
      else if(used<64) rows[used++]={src,dst,row,fn,uint8_t(n),1};
    }
    if(src==0x2001 && dst==0x4001 && fn==12 && row==0x0305) {
      nd=copy(demand,r,n);
      demandTime={t,n>0};
      const bool ok=n>=6;
      set(HeatByte,ok?r[0]:0,t,ok && r[0]!=255);
      set(CoolByte,ok?r[2]:0,t,ok && r[2]!=255);
      int cmd=ok?be16(r+4):65535;
      set(Request,cmd,t,cmd!=65535);
    }
    if(src==0x4001 && dst==0x2001 && fn==6) {
      if(row==0x0316) {
        nf=copy(feedback,r,n);
        feedbackTime={t,n>0};
        int code=n>=6?(r[0]&15):255;
        set(Stage,code,t,code<=3);
      }
      if(row==0x0306) set(BlowerState,n>=10?r[9]:0,t,n>=10 && r[9]!=255);
      if(row==0x0302) {
        ++sensorRows;
        ns=copy(sensors,r,n);
        sensorTime={t,n>0};
        bool oat=false,lat=false;
        if(n%4==0) for(int i=0;i<n;i+=4) {
          int v=int16_t(be16(r+i+2));
          if(r[i]!=1 || v < -40*16 || v>250*16 || v==-1) continue;
          if(r[i+1]==0x11) {set(Outdoor,v,t); oat=true;}
          if(r[i+1]==0x14) {set(Supply,v,t); lat=true;}
        }
        if(!oat) set(Outdoor,0,t,false);
        if(!lat) set(Supply,0,t,false);
      }
    }
    if(src==0x2001 && fn==6 && row==0x3d02) {
      ++zoneRows;
      int v=n>=41?int16_t(be16(r+3)):0;
      set(Zone1,v,t,n>=41 && r[0]==0xa5 && be16(r+1)!=0 && v>=32*16 && v<=120*16);
    }
  }
};
struct Monitor {
  // Diagnostic observers may inspect a validated frame before it is discarded.
  void (*onFrame)(const uint8_t *,uint32_t)=nullptr;
#ifdef DEVKIT_TRACE_RX
  // The first discarded alignment after a valid frame is the only candidate
  // header. Never interpret subsequent byte shifts as further message IDs.
  void (*onLoss)(const uint8_t *,size_t,uint32_t)=nullptr;
#endif
    bool losing=false;
    uint32_t lossRuns=0;
  Observation obs;
  uint32_t bytes=0, frames=0, discarded=0, badCrc=0, rejected=0, demandFrames=0;
  bool wall=false, indoor=false, samSource=false, samTarget=false;
  bool diagInUse=false;
  // Metadata for correlating the last CRC-valid reply. Never store zone names.
  struct Header {
    uint16_t src=0,dst=0,reg=0;
    uint8_t fn=0,len=0,error=0;
    bool standard=false;
  } last;
  // Only the CRC-checked room ACK sent to our diagnostic address. The
  // payload can be inspected even if a field fails semantic validation.
  static constexpr size_t roomSize=29;
  uint8_t roomAck[roomSize]={};
  static constexpr size_t targetPrefix=28;
  uint8_t targetAck[targetPrefix]={};
  Stamp room, zone, rpm, flow;
  uint16_t rpmValue=0, flowValue=0, roomPeer=0, zonePeer=0;
  uint8_t temp=0, humidity=0, mode=0, fan=0, heat=0, cool=0;
  static bool sam(uint16_t addr) { return addr==0x9201 || addr==0x9301; }
  bool partial() const { return used!=0; }
  bool pairedRows(uint32_t now) const {
    return room.fresh(now) && zone.fresh(now) && roomPeer==zonePeer &&
           obs.roomUnit==obs.targetUnit;
  }
  void expire(uint32_t now) {
    obs.expire(now);
    Stamp *rows[]={&room,&zone,&rpm,&flow};
    for(Stamp *s : rows) if (!s->fresh(now)) s->valid=false;
  }
  void push(uint8_t b,uint32_t now) {
    ++bytes;
    data[used++]=b;
    consume(false,now);
  }
  void gap(uint32_t now) { consume(true,now); }
 private:
  uint8_t data[265]={};
  size_t used=0;
  void consume(bool end,uint32_t now) {
    size_t pos=0;
    while(used-pos>=10) {
      const uint8_t *p=data+pos;
      size_t n=10u+p[4];
      bool failed=false;
      if (used-pos<n) {
        if (!end) break;
      } else if (be16(p+2) && be16(p) && p[7]) {
        if (crc(p,n-2)==(p[n-2] | (uint16_t(p[n-1])<<8))) {
          ++frames;
          observe(p,now);
          losing=false;
          if(onFrame) onFrame(p,now);
          pos+=n;
          continue;
        }
        failed=true;
      }
      loss(p,used-pos,now);
      if(failed)++badCrc;
      ++discarded;
      ++pos;
    }
    if (end) {
      if(used>pos)loss(data+pos,used-pos,now);
      discarded+=used-pos; pos=used;
    }
    if (pos) {
      used-=pos;
      memmove(data,data+pos,used);
      memset(data+used,0,pos);
    }
  }
  void loss(const uint8_t *p,size_t n,uint32_t now){
      if(losing)return;
    losing=true;
      ++lossRuns;
#ifdef DEVKIT_TRACE_RX
      if(onLoss)onLoss(p,n,now);
#else
      (void)p;(void)n;(void)now;
#endif
  }
  void observe(const uint8_t *p,uint32_t now) {
    uint16_t dst=be16(p), src=be16(p+2);
    wall |= src==0x2001;
    indoor |= src==0x4001;
    samSource |= sam(src);
    samTarget |= sam(dst);
    // An installer looking for a second accessory is not an occupant.
    // Any response from either accessory address still latches samSource.
    const bool identityProbe=(src==0x1f01 || src==0x2001) && p[4]==3 && !p[5] && !p[6] &&
      p[7]==11 && !p[8] && be16(p+9)==0x0104;
    diagInUse |= src==0x9301 || (dst==0x9301 && !identityProbe);
    last={src,dst,0,p[7],p[4],uint8_t(p[4]==1?p[8]:0),!p[5] && !p[6]};
    if(p[4]<3 || p[5] || p[6] || p[8]) return;
    uint16_t row=be16(p+9);
    last.reg=row;
    const uint8_t *r=p+11;
    int n=p[4]-3;
    obs.equipment(src,dst,p[7],row,r,n,now);
    if(src==0x2001 && dst==0x4001 && p[7]==0x0c && row==0x0305 && n>0) ++demandFrames;
    if(src==0x4001 && dst==0x2001 && p[7]==6) {
      if(row==0x0306) {
        rpm.valid=false;
        if(n>=3 && be16(r+1)!=0xffff) { rpmValue=be16(r+1); rpm={now,true}; }
        else ++rejected;
      }
      if(row==0x0316) {
        flow.valid=false;
        if(n>=6 && be16(r+4)!=0xffff) { flowValue=be16(r+4); flow={now,true}; }
        else ++rejected;
      }
    }
    if(src!=0x2001 || (p[7]!=6 && p[7]!=0x0c)) return;
    // A full wall reply may be addressed to a diagnostic reader or another
    // accessory. Partial writes can contain unrelated bytes in unused fields.
    if(p[7]==0x0c && ((!sam(dst) && dst!=0xf1f1) || n<3 || r[0]!=1 || r[1]!=0 || r[2]!=0)) return;
    if(p[7]==6 && (dst==src || dst==0xf1f1)) return;
    if(row==0x3b02) {
      if(p[7]==6 && dst==0x9301 && n==int(roomSize)) memcpy(roomAck,r,roomSize);
      room.valid=false;
      if(n!=29 || r[1]>1 || r[0]>1 || r[2]!=0 ||
         (r[1] ? (!r[3] || r[3]>49) : (r[3]<32 || r[3]>120)) || r[11]>100 ||
         ((r[22]&15)>2 && (r[22]&15)!=5)) {
        obs.set(RoomF16,0,now,false); obs.set(RoomC16,0,now,false);
        ++rejected; return;
      }
      obs.roomUnit=r[1];
      obs.set(RoomF16,int(r[3])*16,now,r[1]==0);
      obs.set(RoomC16,int(r[3])*16,now,r[1]==1);
      temp=r[3]; humidity=r[11]; mode=r[22]&15;
      roomPeer=dst; room={now,true};
    }
    if(row==0x3b03) {
      if(p[7]==6 && dst==0x9301 && n==150) memcpy(targetAck,r,targetPrefix);
      zone.valid=false;
      if(n!=150 || r[1]>1 || r[0]>1 || r[2]!=0 || r[3]>3 ||
         (r[1] ? (!r[12] || !r[20] || r[12]>49 || r[20]>49) :
                 (r[12]<32 || r[12]>120 || r[20]<32 || r[20]>120))) {
        obs.set(Fan,0,now,false); obs.set(HeatTarget,0,now,false); obs.set(CoolTarget,0,now,false);
        ++rejected; return;
      }
      obs.targetUnit=r[1];
      obs.set(Fan,r[3],now); obs.set(HeatTarget,r[12],now); obs.set(CoolTarget,r[20],now);
      fan=r[3]; heat=r[12]; cool=r[20]; zonePeer=dst; zone={now,true};
    }
  }
};
}
