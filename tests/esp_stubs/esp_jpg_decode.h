#pragma once
#include <stddef.h>
#include <stdint.h>
#include <vector>
typedef int jpg_scale_t;
// Host stub: "decodes" a synthetic image. test_paint() fills RGB for decoded coordinates (after the scale).
static int test_img_w=400,test_img_h=296;
typedef void (*PaintFn)(int x,int y,uint8_t *rgb);
static PaintFn test_paint=nullptr;
inline int esp_jpg_decode(size_t,jpg_scale_t scale,size_t (*)(void*,size_t,uint8_t*,size_t),bool (*write)(void*,uint16_t,uint16_t,uint16_t,uint16_t,uint8_t*),void *arg){
 int w=test_img_w>>scale,h=test_img_h>>scale;
 write(arg,0,0,(uint16_t)w,(uint16_t)h,nullptr);
 for(int y0=0;y0<h;y0+=16){
  int hb=h-y0<16?h-y0:16;std::vector<uint8_t> buf(3*w*hb);
  for(int j=0;j<hb;j++)for(int i=0;i<w;i++){uint8_t *v=&buf[3*(j*w+i)];v[0]=v[1]=v[2]=90;if(test_paint)test_paint(i,y0+j,v);}
  if(!write(arg,0,(uint16_t)y0,(uint16_t)w,(uint16_t)hb,buf.data()))return 1;
 }
 return 0;
}
