#include <cassert>
#include <cstdio>
#include "../DragRace_ESP32/RoiLogic.h"
int main(){
 assert(inRaceROI(5,100,400,296));            // whole width is used
 assert(inRaceROI(395,100,400,296));
 assert(!inRaceROI(200,20,400,296));          // top 15 % ignored
 assert(!inRaceROI(200,290,400,296));         // bottom 10 % ignored
 assert(minBlobPixels(400,296)==120);
 assert(minBlobPixels(160,120)==24||minBlobPixels(160,120)>24); // scaled down for small images, never below 24
 assert(minBlobPixels(160,120)<120);
 assert(minBlobPixels(100,60)==24);
 BlobOut b=blobOut(500,100,100,40,40,400,296,120);
 assert(b.pixels==500&&b.cx==300&&b.w==100);   // centre (120/400), width 40/400
 BlobOut none=blobOut(80,100,100,40,40,400,296,120);
 assert(none.pixels==0&&none.w==0);            // below the minimum: reported as not detected
 BlobOut edge=blobOut(900,0,50,60,60,400,296,120);
 assert(edge.cx==75&&edge.w==150);
 puts("ROI window and blob conversion PASS");
}
