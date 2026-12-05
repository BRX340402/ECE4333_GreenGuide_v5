#pragma once
#include "esp_camera.h"
#include "esp_jpg_decode.h"
#include "RedDetector.h"
#include "RoiLogic.h"
#include <string.h>
// Reuses Test23's 4x4 connected-region algorithm; GREEN and RED only (no blue, no FOMO inference).
struct RoiJpeg {
 const uint8_t *src;size_t bytes;int w,h;
 uint8_t *red,*green;
};
static size_t roiRead(void *arg,size_t i,uint8_t *dst,size_t n){
 RoiJpeg *p=(RoiJpeg*)arg;
 if(i>=p->bytes)return 0;
 if(n>p->bytes-i)n=p->bytes-i;
 if(dst)memcpy(dst,p->src+i,n);
 return n;
}
static bool roiWrite(void *arg,uint16_t x,uint16_t y,uint16_t w,uint16_t h,uint8_t *data){
 RoiJpeg *p=(RoiJpeg*)arg;
 if(!data){return x||y ? true : w==(uint16_t)p->w&&h==(uint16_t)p->h;}
 if(x+w>p->w||y+h>p->h)return false;
 const int gridW=(p->w+3)/4;
 for(unsigned j=0;j<h;j++)for(unsigned i=0;i<w;i++){
  const int px=x+i,py=y+j;
  if(!inRaceROI(px,py,p->w,p->h))continue;
  const uint8_t *v=data+3*(j*w+i); // Test23 JPEG decoder supplies RGB888
  const int cell=(py/4)*gridW+(px/4);
  const bool leftThird=px*100<p->w*34||px*100>p->w*66;   // both outer thirds (signs can stand on either side)
  if(redPixel(v[0],v[1],v[2])||(leftThird&&redPixelDim(v[0],v[1],v[2])))p->red[cell]++;
  if(greenPixel(v[0],v[1],v[2]))p->green[cell]++;
 }
 return true;
}
// Analysis size is at most 400x400 (the JPEG decoder scales down by 2/4/8). out[0] = largest RED blob, out[1] = largest GREEN blob.
static bool scanRaceROI(const camera_fb_t *fb,uint8_t *red,uint8_t *green,uint16_t *queue,RedRegion out[2]){
 if(!fb||fb->format!=PIXFORMAT_JPEG)return false;
 int scale=0;
 while(scale<3&&((fb->width>>scale)>400||(fb->height>>scale)>400))scale++;
 int w=fb->width>>scale,h=fb->height>>scale;
 if(w>400||h>400||w<16||h<16)return false;
 memset(red,0,10000);memset(green,0,10000);
 RoiJpeg p={fb->buf,fb->len,w,h,red,green};
 if(esp_jpg_decode(fb->len,(jpg_scale_t)scale,roiRead,roiWrite,&p)!=ESP_OK)return false;
 const int minPx=minBlobPixels(w,h);
 out[0]=largestRedRegion(red,queue,w,h,minPx);
 out[1]=largestRedRegion(green,queue,w,h,minPx);
 return true;
}
