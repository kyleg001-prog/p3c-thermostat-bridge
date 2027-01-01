#pragma once
#include "nvs.h"

namespace p3c {
// A durable request is consumed before any Zigbee task starts. If interrupted,
// complete it at the next startup. Never erase the whole NVS partition.
inline bool requestPairingReset(){
  nvs_handle_t h;
  if(nvs_open("wallbridge",NVS_READWRITE,&h)!=ESP_OK)return false;
  uint8_t check=0;
  auto rc=nvs_set_u8(h,"pair_reset",1);
  if(rc==ESP_OK)rc=nvs_commit(h);
  if(rc==ESP_OK)rc=nvs_get_u8(h,"pair_reset",&check);
  nvs_close(h);
  return rc==ESP_OK && check==1;
}

enum class ResetResult { None, Complete, Failed };
inline ResetResult finishPairingReset(){
  nvs_handle_t h;
  if(nvs_open("wallbridge",NVS_READWRITE,&h)!=ESP_OK)return ResetResult::Failed;
  uint8_t pending=0;
  auto rc=nvs_get_u8(h,"pair_reset",&pending);
  if(rc==ESP_ERR_NVS_NOT_FOUND || (rc==ESP_OK && !pending)){
    nvs_close(h);
    return ResetResult::None;
  }
  if(rc!=ESP_OK || pending!=1){nvs_close(h);return ResetResult::Failed;}
  nvs_handle_t radio;
  rc=nvs_open("zigbee",NVS_READWRITE,&radio);
  if(rc==ESP_OK){
    rc=nvs_erase_all(radio);
    if(rc==ESP_OK)rc=nvs_commit(radio);
    nvs_close(radio);
  }
  // Clear the local configuration and diagnostic history only. Keep the
  // marker until the final step so power loss cannot start a partial join.
  const char* keys[]={"member","setup40","sam4","sam_miss","sam_src","paused","diag40","last_stop","rst_used"};
  for(auto key:keys){
    if(rc!=ESP_OK)break;
    rc=nvs_erase_key(h,key);
    if(rc==ESP_ERR_NVS_NOT_FOUND)rc=ESP_OK;
  }
  if(rc==ESP_OK)rc=nvs_commit(h);
  if(rc==ESP_OK)rc=nvs_erase_key(h,"pair_reset");
  if(rc==ESP_OK)rc=nvs_commit(h);
  nvs_close(h);
  return rc==ESP_OK?ResetResult::Complete:ResetResult::Failed;
}
}
