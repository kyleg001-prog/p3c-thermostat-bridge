#pragma once
#include <stdint.h>
#include <cassert>
#include <map>
#include <string>
using nvs_handle_t=int;
enum {ESP_OK=0, ESP_FAIL, ESP_ERR_NVS_NOT_FOUND, NVS_READWRITE};
using Store=std::map<std::string,int>;
static Store db[2], shadow[2];
static int step=0, failAt=0;
static bool failing(){return ++step==failAt;}
inline int nvs_open(const char *key,int,nvs_handle_t *h){
  if(failing())return ESP_FAIL;
  std::string s(key);
  assert(s=="wallbridge" || s=="zigbee");
  *h=s=="zigbee";
  shadow[*h]=db[*h];
  return ESP_OK;
}
inline int nvs_set_u8(int h,const char*k,uint8_t v){
  if(failing())return ESP_FAIL;
  shadow[h][k]=v;return ESP_OK;
}
inline int nvs_get_u8(int h,const char*k,uint8_t *v){
  if(failing())return ESP_FAIL;
  if(!shadow[h].count(k))return ESP_ERR_NVS_NOT_FOUND;
  *v=shadow[h][k];return ESP_OK;
}
inline int nvs_erase_all(int h){
  assert(h==1);
  if(failing())return ESP_FAIL;
  shadow[h].clear();return ESP_OK;
}
inline int nvs_get_u16(int h,const char*k,uint16_t *v){
  if(failing())return ESP_FAIL;
  if(!shadow[h].count(k))return ESP_ERR_NVS_NOT_FOUND;
  *v=shadow[h][k];return ESP_OK;
}
inline int nvs_set_u16(int h,const char*k,uint16_t v){
  if(failing())return ESP_FAIL;
  shadow[h][k]=v;return ESP_OK;
}
inline int nvs_commit(int h){
  if(failing())return ESP_FAIL;
  db[h]=shadow[h];return ESP_OK;
}
inline void nvs_close(int){}

inline int nvs_erase_key(int h,const char*k){
  if(failing())return ESP_FAIL;
  return shadow[h].erase(k)?ESP_OK:ESP_ERR_NVS_NOT_FOUND;
}
