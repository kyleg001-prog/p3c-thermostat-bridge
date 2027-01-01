#pragma once
#include "Bus.h"

namespace bus {
// USB diagnostics only. All times are software observations in milliseconds.
// Each loss spans consecutive parser discards until the next validated frame.
struct RxTrace {
  struct Tag {
    uint16_t src=0,dst=0,row=0;
    uint8_t fn=0,len=0;
    bool operator==(const Tag &v) const {
      return src==v.src && dst==v.dst && fn==v.fn && row==v.row && len==v.len;
    }
    static Tag from(const uint8_t *p,size_t n) {
      if(n<8)return {};
      uint16_t row=0;
      if(n>=11 && p[4]>=3 && !p[5] && !p[6] && !p[8])row=be16(p+9);
      return {be16(p+2),be16(p),row,p[7],p[4]};
    }
    static bool known(uint16_t a){
      return a==0x2001 || a==0x4001 || a==0x4101 || Monitor::sam(a) || a==0xf1f1;
    }
    static Tag candidate(const uint8_t *p,size_t n) {
      Tag h=from(p,n);
      if(!known(h.src) || !known(h.dst) || h.src==h.dst || !h.row ||
         (h.fn!=6 && h.fn!=11 && h.fn!=12))return {};
      return h;
    }
  };
  struct Seen { Tag tag; uint32_t at=0; };
  struct Loss {
    uint32_t at=0, bad=0, dropped=0;
    Seen before,tx,after;
    Tag suspect;
    bool complete=false;
    uint32_t priorMs=0;
    bool matched=false;
    bool missingByte=false;
  };
  struct Interval { Seen last; uint32_t ms=0; };
  static constexpr unsigned capacity=4, longCount=4, kinds=64;
  Seen previous,tx,table[kinds]{};
  Loss losses[capacity]{};
  Interval slow[longCount]{};
  unsigned total=0,used=0,intervals=0,untracked=0;
  bool open=false;
  unsigned polls=0,afterLoss=0,afterCrc=0,shortMatch=0;
  unsigned rowReads=0,nearReads=0,nearLoss=0,otherLoss=0,nearPoll=0,nearPollLoss=0;
  bool watching=false,nearReply=false,damaged=false;
  // Compare against the fixed 13-byte poll with any one byte omitted.
  // A match is diagnostic only. Never reconstruct a frame for the parser.
  static bool shortPoll(const uint8_t *p,size_t n){
    if(n<12)return false;
    uint8_t q[13]={0x41,1,0x40,1,3,0,0,11,0,3,10};
    const auto sum=crc(q,11);q[11]=uint8_t(sum);q[12]=uint8_t(sum>>8);
    size_t i=0;
    while(i<12 && p[i]==q[i])++i;
    return !memcmp(p+i,q+i+1,12-i);
  }

  Seen *find(const Tag &h){
    for(unsigned i=0;i<used;++i)if(table[i].tag==h)return &table[i];
    return nullptr;
  }
  void start(const Monitor &m,const uint8_t *p,size_t n,uint32_t now){
    Loss &e=losses[total++%capacity];
    e={}; e.at=now; e.bad=m.badCrc; e.dropped=m.discarded;
    e.before=previous; e.tx=tx;
    e.suspect=Tag::candidate(p,n);
    e.missingByte=shortPoll(p,n);
    if(e.suspect.fn){
      e.complete=n>=10u+e.suspect.len;
      if(const Seen *v=find(e.suspect)){
        e.matched=true;
        e.priorMs=now-v->at;
      }
    }
    if(watching && !damaged && now-tx.at<=100){
      damaged=true;
      if(nearReply)++nearLoss;else ++otherLoss;
    }
    open=true;
  }
  void sent(const uint8_t *p,size_t n,uint32_t now){
    tx={Tag::from(p,n),now};
    const auto &h=tx.tag;
    watching=h.src==0x9201 && h.dst==0x2001 && h.fn==11 && h.len==3 &&
      (h.row==0x3b02 || h.row==0x3b03);
    if(!watching)return;
    ++rowReads;
    damaged=false;
    nearReply=previous.tag==Tag{0x4001,0x2001,0x030a,6,17} && now-previous.at<=100;
    if(nearReply)++nearReads;
  }
  void valid(const Monitor &m,uint32_t now){
    const auto &h=m.last;
    previous={{h.src,h.dst,h.reg,h.fn,h.len},now};
    const bool poll=h.src==0x4001 && h.dst==0x4101 && h.fn==11 && h.reg==0x030a && h.len==3;
    if(poll)++polls;
    // Stop at the first valid frame, even if it is unrelated.
    if(watching){
      if(nearReply && poll && now-tx.at<=100){
        ++nearPoll;
        if(damaged)++nearPollLoss;
      }
      watching=false;
    }
    if(open){
      Loss &e=losses[(total-1)%capacity];
      e.after=previous; e.bad=m.badCrc-e.bad; e.dropped=m.discarded-e.dropped;
      e.missingByte=e.missingByte && e.dropped==12;
      if(e.missingByte)++shortMatch;
      if(poll){++afterLoss;if(e.bad)++afterCrc;}
      open=false;
    }
    // Look for infrequent valid headers independently of any damaged traffic.
    if(Seen *v=find(previous.tag)){
      uint32_t dt=now-v->at;
      if(dt>=600000)slow[intervals++%longCount]={previous,dt};
      *v=previous;
    } else if(used<kinds)table[used++]=previous;
    else ++untracked;
  }
  template<class Out> static void tag(Out &out,const char *name,const Tag &h){
    if(!h.fn){out.printf(" %s:-",name);return;}
    out.printf(" %s:%04X>%04X/%02X/%04X/%u",name,unsigned(h.src),unsigned(h.dst),
      unsigned(h.fn),unsigned(h.row),unsigned(h.len));
  }
  template<class Out> void print(Out &out,const Monitor &m) const {
    out.printf("row_reads=%u near_reads=%u near_loss=%u other_loss=%u near_poll=%u near_poll_loss=%u\n",
      rowReads,nearReads,nearLoss,otherLoss,nearPoll,nearPollLoss);
    out.printf("poll_030a=%u loss_then_030a=%u crc_then_030a=%u short_030a=%u\n",
      polls,afterLoss,afterCrc,shortMatch);
    out.printf("rx_loss_runs=%u rx_slow=%u rx_kinds=%u rx_untracked=%u\n",total,intervals,used,untracked);
    for(unsigned i=0;i<capacity && i<total;++i){
      const auto &e=losses[(total-i-1)%capacity];
      const bool active=!i && open;
      out.printf("loss #%u at_ms:%u crc:%u drop:%u open:%u",total-i,unsigned(e.at),
        unsigned(active?m.badCrc-e.bad:e.bad),unsigned(active?m.discarded-e.dropped:e.dropped),
        unsigned(active));
      tag(out,"prev",e.before.tag);
      if(e.before.tag.fn)out.printf(" ago_ms:%u",unsigned(e.at-e.before.at));
      tag(out,"guess",e.suspect);
      if(!active && e.missingByte)out.printf(" short030a:1");
      if(e.suspect.fn)out.printf(" complete:%u",unsigned(e.complete));
      if(e.matched)out.printf(" prior_good_ms:%u",unsigned(e.priorMs));
      tag(out,"next",e.after.tag);
      if(e.after.tag.fn)out.printf(" later_ms:%u",unsigned(e.after.at-e.at));
      tag(out,"tx",e.tx.tag);
      if(e.tx.tag.fn)out.printf(" tx_ago_ms:%u",unsigned(e.at-e.tx.at));
      out.printf("\n");
    }
    for(unsigned i=0;i<longCount && i<intervals;++i){
      const auto &v=slow[(intervals-i-1)%longCount];
      out.printf("slow #%u at_ms:%u gap_ms:%u",intervals-i,unsigned(v.last.at),unsigned(v.ms));
      tag(out,"good",v.last.tag);out.printf("\n");
    }
  }
};
}
