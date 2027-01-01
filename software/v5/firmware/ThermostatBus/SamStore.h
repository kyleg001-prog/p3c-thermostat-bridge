#pragma once
#include "nvs.h"
#include "SamSetup.h"

namespace p3c {
// Absent on r3 upgrades. Only the setup result and a reason code persist.
// Never persist live proof, a prepared UART, commands or raw bus traffic.
struct SamStore {
  using Sam=bus::SamSetup;
  uint8_t mode=0,miss=0;
  uint16_t source=0;
  bool failed=false, flushed=false;
  uint32_t at=0;
  bool load(Sam &s) {
    nvs_handle_t h;
    if(nvs_open("wallbridge",NVS_READWRITE,&h)!=ESP_OK)return false;
    auto rc=nvs_get_u8(h,"sam4",&mode);
    if(rc==ESP_ERR_NVS_NOT_FOUND){mode=0;rc=ESP_OK;}
    if(rc==ESP_OK)rc=nvs_get_u8(h,"sam_miss",&miss);
    if(rc==ESP_ERR_NVS_NOT_FOUND){miss=0;rc=ESP_OK;}
    if(rc==ESP_OK)rc=nvs_get_u16(h,"sam_src",&source);
    if(rc==ESP_ERR_NVS_NOT_FOUND){source=0;rc=ESP_OK;}
    nvs_close(h);
    if(rc!=ESP_OK || mode>Sam::Cancelled || miss>=Sam::Count)return false;
    s.mode=Sam::Mode(mode);s.last=Sam::Reason(miss);s.source=source;
    return true;
  }
  bool due(const Sam &s,uint32_t t) const {
    return !failed && (mode!=s.mode ||
      ((miss!=s.last || source!=s.source) && (!flushed || t-at>=60000u)));
  }
  bool save(const Sam &s,uint32_t t) {
    nvs_handle_t h;
    if(nvs_open("wallbridge",NVS_READWRITE,&h)!=ESP_OK){failed=true;return false;}
    auto rc=mode==s.mode?ESP_OK:nvs_set_u8(h,"sam4",s.mode);
    if(rc==ESP_OK && miss!=s.last)rc=nvs_set_u8(h,"sam_miss",s.last);
    if(rc==ESP_OK && source!=s.source)rc=nvs_set_u16(h,"sam_src",s.source);
    if(rc==ESP_OK)rc=nvs_commit(h);
    nvs_close(h);
    if(rc!=ESP_OK){failed=true;return false;}
    failed=false;flushed=true;at=t;mode=s.mode;miss=s.last;source=s.source;
    return true;
  }
};
}
