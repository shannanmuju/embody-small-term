#include "protocol.h"
#include "app_config.h"
#include <string.h>
void put_u16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
void put_u32(uint8_t *p,uint32_t v){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(v>>(8*i));}
int16_t read_be_i16(const uint8_t *p){return (int16_t)(((uint16_t)p[0]<<8)|p[1]);}
float heading_step(float h,float z,float dt){h+=z*dt;while(h>=180.0f)h-=360.0f;while(h< -180.0f)h+=360.0f;return h;}
uint16_t crc16_ccitt(const uint8_t *p,size_t n){
 uint16_t c=0xffff;while(n--){c^=(uint16_t)*p++<<8;for(unsigned j=0;j<8;j++)c=(uint16_t)((c&0x8000)?(c<<1)^0x1021:c<<1);}return c;
}
size_t frame_encode(uint8_t *o,uint8_t type,uint32_t seq,uint32_t ms,const uint8_t *p,uint16_t n){
 if(n>FRAME_MAX_PAYLOAD)return 0;
 o[0]=0xa5;o[1]=0x5a;o[2]=1;o[3]=type;put_u16(o+4,n);put_u32(o+6,seq);put_u32(o+10,ms);
 if(n)memcpy(o+14,p,n);
 put_u16(o+14+n,crc16_ccitt(o+2,n+12));return n+16;
}
void lidar_parser_reset(LidarParser *p,int descriptor){memset(p,0,sizeof(*p));p->streaming=descriptor?0:1;}
int lidar_feed(LidarParser *p,uint8_t b,LidarPoint *o){
 static const uint8_t desc[7]={0xa5,0x5a,5,0,0,0x40,0x81};
 if(!p->streaming){
  if(b==desc[p->desc_n]){if(++p->desc_n==7){p->streaming=1;p->desc_n=0;}}
  else p->desc_n=(b==0xa5)?1:0;
  return 0;
 }
 p->record[p->record_n++]=b;
 if(p->record_n<5)return 0;
 uint8_t *r=p->record;
 uint16_t a=(uint16_t)((r[1]>>1)|((uint16_t)r[2]<<7));
 /* S and inverse-S must differ, check bit is 1, angle is in [0,360). */
 if((((r[0]^(r[0]>>1))&1)==0)||!(r[1]&1)||a>=360U*64U){
  memmove(r,r+1,4);p->record_n=4;p->invalid_bytes++;return 0;
 }
 p->record_n=0;
 uint16_t d=(uint16_t)(r[3]|((uint16_t)r[4]<<8));
 if(r[0]&1)p->scans++;
 if((r[0]>>2)==0 || d<APP_LIDAR_MIN_MM*4U || d>APP_LIDAR_MAX_MM*4U){p->rejected++;return 0;}
 o->angle_q6=a;o->distance_q2=d;o->quality=r[0]>>2;o->start=r[0]&1;p->valid++;return 1;
}
