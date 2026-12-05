#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
// Hue +/-20 degrees, saturation >=45%, value >=60; decoder supplies RGB.
static bool redPixel(uint8_t r,uint8_t g,uint8_t b){
 int low=g<b?g:b,delta=(int)r-low;
 return r>=60&&r>=g&&r>=b&&delta*100>=45*(int)r&&abs((int)g-b)*3<=delta;
}
// Left third of the image (lens shading / white balance make a RED board there darker and less saturated: in camera1..5.csv the
// red board always vanished when its centre reached about 26-28 % of the image width): relaxed value and saturation.
static bool redPixelDim(uint8_t r,uint8_t g,uint8_t b){
 int low=g<b?g:b,delta=(int)r-low;
 return r>=38&&r>=g&&r>=b&&delta*100>=33*(int)r&&abs((int)g-b)*3<=delta;
}
// Blue cone: hue 200-250 degrees, saturation >=60%, value >=45%.
// Require blue to exceed green by 25 RGB counts to reject dark bluish backgrounds.
static bool bluePixel(uint8_t r,uint8_t g,uint8_t b){
 if(b<115||r>b||g>b||(int)b-(int)g<25)return false;
 int mn=r<g?r:g,delta=(int)b-mn;
 if(delta*100<60*(int)b)return false;
 int hx=(int)r-(int)g;               // hue = 240 + 60*(r-g)/delta
 return hx*60>=-40*delta&&hx*60<=10*delta;
}
// Lower-brightness green threshold without classifying black/gray as green.
// Pixel is assumed RGB888, as in the existing red classifier.
// Test21: pure per-pixel classifiers; green and blue are computed for every JPEG.
static bool greenPixel(uint8_t r,uint8_t g,uint8_t b){
 const int minRB=r<b?r:b;
 // Stricter than before: under dim yellow light a white wall is tinted slightly green by the auto white balance (g only a little above r and b).
 // A real green board is clearly more saturated: g must exceed r by 12 counts AND 10 %, and exceed min(r,b) by 30 %.
 return g>=35 && (int)g-(int)r>=12 && (int)g-(int)r>=(int)g/10 && (int)g-(int)b>=10 &&
        ((int)g-minRB)*100 >= 30*(int)g;
}
struct RedRegion {int components=0,pixels=0,x=0,y=0,w=0,h=0,imageW=0,imageH=0;};
// 4x4 cells preserve counts from the decoded image; isolated one-pixel noise is ignored.
static RedRegion largestRedRegion(uint8_t *cells,uint16_t *queue,int width,int height,int minimum=100){
 int components=0;RedRegion best;best.imageW=width;best.imageH=height;int gw=(width+3)/4,gh=(height+3)/4;
 for(int start=0;start<gw*gh;start++){
  if(cells[start]<2)continue;
  int head=0,tail=0,sum=cells[start],xmin=start%gw,xmax=xmin,ymin=start/gw,ymax=ymin;
  cells[start]=0;queue[tail++]=start;
  while(head<tail){int v=queue[head++],x=v%gw,y=v/gw;
   for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
    int nx=x+dx,ny=y+dy;if(nx<0||ny<0||nx>=gw||ny>=gh)continue;
    int n=ny*gw+nx;if(cells[n]<2)continue;
    sum+=cells[n];cells[n]=0;queue[tail++]=n;
    if(nx<xmin)xmin=nx;if(nx>xmax)xmax=nx;if(ny<ymin)ymin=ny;if(ny>ymax)ymax=ny;
   }
  }
  if(sum>=minimum)components++;
  if(sum>best.pixels){best.pixels=sum;best.x=xmin*4;best.y=ymin*4;best.w=((xmax+1)*4<width?(xmax+1)*4:width)-best.x;best.h=((ymax+1)*4<height?(ymax+1)*4:height)-best.y;}
 }
 best.components=components;return best;
}
