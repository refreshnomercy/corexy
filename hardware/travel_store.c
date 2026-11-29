#include "travel_store.h"

#ifdef COREXY_FLASH_TRAVEL
/* Two dedicated 1 KiB pages. Program ends at F000; servo owns F800/FC00. */
#define TRAVEL_FIRST 0x0800F000u
#define TRAVEL_COMMIT 0x5452u
#define TRAVEL_RULE 0x0101u /* 1 mm origin retreat, 1 mm far-wall safety margin */
#if FLASH_PAGE_SIZE != 0x400u
#error "Travel store requires 1 KiB flash pages"
#endif
#ifndef TRAVEL_FLASH_READ
#define TRAVEL_FLASH_READ(address) (*(volatile const uint16_t *)(uintptr_t)(address))
#endif
typedef struct { uint16_t seq, x, y, rule, crc, commit; } Travel_Record;
static uint8_t travel_available(void)
{
  uint16_t size = TRAVEL_FLASH_READ(FLASHSIZE_BASE);
  return size == 64u || size == 128u;
}
static uint16_t travel_crc(const Travel_Record *r)
{
  uint16_t words[4], crc=0xffffu;
  uint8_t i, bit;
  words[0]=r->seq; words[1]=r->x; words[2]=r->y; words[3]=r->rule;
  for(i=0u;i<4u;++i) {
    crc ^= words[i];
    for(bit=0u;bit<16u;++bit) crc=(uint16_t)((crc<<1)^((crc&0x8000u)?0x1021u:0u));
  }
  return crc;
}
static uint8_t travel_read(uint32_t addr, Travel_Record *r)
{
  r->seq=TRAVEL_FLASH_READ(addr); r->x=TRAVEL_FLASH_READ(addr+2u);
  r->y=TRAVEL_FLASH_READ(addr+4u); r->rule=TRAVEL_FLASH_READ(addr+6u);
  r->crc=TRAVEL_FLASH_READ(addr+8u); r->commit=TRAVEL_FLASH_READ(addr+10u);
  return r->commit==TRAVEL_COMMIT && r->rule==TRAVEL_RULE &&
    r->x>=2000u && r->x<=30000u && r->y>=2000u && r->y<=30000u && r->crc==travel_crc(r);
}
static uint32_t travel_latest(Travel_Record *r)
{
  Travel_Record other;
  uint8_t a, b;
  if(!travel_available()) return 0u;
  a=travel_read(TRAVEL_FIRST,r); b=travel_read(TRAVEL_FIRST+FLASH_PAGE_SIZE,&other);
  if(b && (!a || (uint16_t)(other.seq-r->seq)<0x8000u)) {
    *r=other; return TRAVEL_FIRST+FLASH_PAGE_SIZE;
  }
  return a ? TRAVEL_FIRST : 0u;
}
uint8_t TravelStore_Load(float *x_max, float *y_max)
{
  Travel_Record r;
  if(!travel_latest(&r)) return 0u;
  *x_max=(float)r.x/100.0f; *y_max=(float)r.y/100.0f; return 1u;
}
HAL_StatusTypeDef TravelStore_Save(float x_max, float y_max)
{
  Travel_Record r, check;
  uint16_t words[6];
  uint32_t previous, next, page_error;
  uint8_t i;
  HAL_StatusTypeDef result;
  FLASH_EraseInitTypeDef erase={0};
  if(!travel_available() || !(x_max>=20.0f && x_max<=300.0f && y_max>=20.0f && y_max<=300.0f)) return HAL_ERROR;
  previous=travel_latest(&r);
  words[1]=(uint16_t)(x_max*100.0f+0.5f); words[2]=(uint16_t)(y_max*100.0f+0.5f);
  if(previous && r.x==words[1] && r.y==words[2]) return HAL_OK;
  next=previous==TRAVEL_FIRST ? TRAVEL_FIRST+FLASH_PAGE_SIZE : TRAVEL_FIRST;
  r.seq=previous ? (uint16_t)(r.seq+1u) : 0u;
  r.x=words[1]; r.y=words[2]; r.rule=TRAVEL_RULE; r.crc=travel_crc(&r);
  words[0]=r.seq; words[3]=r.rule; words[4]=r.crc; words[5]=TRAVEL_COMMIT;
  erase.TypeErase=FLASH_TYPEERASE_PAGES; erase.PageAddress=next; erase.NbPages=1u;
  if(HAL_FLASH_Unlock()!=HAL_OK) return HAL_ERROR;
  result=HAL_FLASHEx_Erase(&erase,&page_error);
  for(i=0u;i<6u && result==HAL_OK;++i)
    result=HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,next+2u*i,words[i]);
  (void)HAL_FLASH_Lock();
  if(result!=HAL_OK || !travel_read(next,&check) || check.seq!=r.seq || check.x!=r.x || check.y!=r.y) return HAL_ERROR;
  return HAL_OK;
}
#else
uint8_t TravelStore_Load(float *x_max, float *y_max) { (void)x_max; (void)y_max; return 0u; }
HAL_StatusTypeDef TravelStore_Save(float x_max, float y_max) { (void)x_max; (void)y_max; return HAL_ERROR; }
#endif
