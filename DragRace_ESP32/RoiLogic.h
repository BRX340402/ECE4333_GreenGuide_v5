#pragma once
#include <stdint.h>
// Sign detection window. Image normalised to 1000 (permille). Signs stand on the LEFT of the car, so the window
// covers the whole width; the top 15 % (sky / far wall) and the bottom 10 % (the car's own bumper) are ignored.
static const int ROI_LEFT_PM=0, ROI_RIGHT_PM=1000;
static const int ROI_TOP_PM=150, ROI_BOTTOM_PM=900;
// Minimum matching pixels for a blob, defined at the 400x296 analysis size and scaled to the real analysis size.
static const int MIN_BLOB_PIXELS_400=120;
static inline int minBlobPixels(int w,int h){
 long m=(long)MIN_BLOB_PIXELS_400*w*h/(400L*296L);
 return m<24?24:(int)m;
}
static inline bool inRaceROI(int x,int y,int width,int height){
 return x*1000>=ROI_LEFT_PM*width && x*1000<ROI_RIGHT_PM*width &&
        y*1000>=ROI_TOP_PM*height && y*1000<ROI_BOTTOM_PM*height;
}
// One detected blob in the form the UNO needs: pixel count, centre x and width in permille of the image width.
// pixels = 0 means "not detected" (below the minimum size).
struct BlobOut{int pixels,cx,w,top,h;};
static inline BlobOut blobOut(int pixels,int x,int y,int w,int h,int imageW,int imageH,int minPixels){
 BlobOut o={0,0,0,0,0};
 if(pixels<minPixels||w<=0||h<=0||imageW<=0||imageH<=0)return o;
 o.pixels=pixels>32000?32000:pixels;
 o.cx=(int)((long)(x+w/2)*1000/imageW);if(o.cx>1000)o.cx=1000;
 o.w=(int)((long)w*1000/imageW);if(o.w>1000)o.w=1000;
 o.top=(int)((long)y*1000/imageH);o.h=(int)((long)h*1000/imageH);
 return o;
}
