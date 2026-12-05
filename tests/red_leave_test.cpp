// Replay of the red-sign frames of camera1.csv (run with log2.csv): the red sign was seen for 12 frames, its width
// estimate put it 270 cm away, then it vanished while the car kept going. The car must still stop soon after.
#include <cstdio>
#include <cassert>
#include <cmath>
#include "../DragRace_UNO/GreenGuide.h"
int main(){
 GreenGuide g;g.signCm=10;g.clearCm=25;g.begin(0,0,0);
 // red frames (cx permille, width permille) from camera1.csv, one frame every 260 ms, car speed 19.5 cm/s from x=113
 const int cx[]={465,455,445,430,420,405,395,375,365,350,325,285},w[]={30,30,30,40,40,50,50,50,70,60,90,90};
 uint32_t t=0;float x=113,y=0;
 // the car is busy with GREEN target at 190 (APPROACH), as in log2
 g.kx[1]=190;g.ky[1]=25;g.kd[1]=50;g.kn[1]=2;g.takeTarget(1,0);
 for(int i=0;i<12;i++){
  g.onFrame(0,0,0,500,cx[i],w[i],x,y,0,0,t);
  float want,k;for(int s=0;s<13;s++){g.step(x,y,0,t,want,k);x+=19.5f*0.02f;t+=20;}
 }
 float want,k;int steps=0;
 while(g.phase!=G_DONE&&steps<2000){g.step(x,y,0,t,want,k);x+=19.5f*0.02f;t+=20;steps++;}
 printf("red replay: DONE=%d after %.1f s, stop x=%.0f cm (red last seen at x=%.0f)\n",g.phase==G_DONE,steps*0.02,x,113+12*19.5*0.26);
 assert(g.phase==G_DONE);
 assert(x<113+12*19.5*0.26+110);   // within ~1.1 m of where red was last seen
 // Second replay: red frames of camera5.csv with the car poses of log7.csv (clock offset: esp = log + 950 ms, found from the stop).
 // The red board stood about 30 cm before the stop point 272.8, i.e. at x~243; the last red frame was seen at x~194.
 {
  GreenGuide h;h.signCm=10;h.clearCm=20;h.begin(0,0,0);
  const int cx2[]={380,380,385,380,370,365,355,330,325,295,270},w2[]={40,40,30,40,40,50,50,60,70,70,60};
  const uint32_t esp[]={92331,92589,92862,93131,93402,93700,93959,94206,94482,94746,95047};
  float x=139.6f,y=-15,want,k;uint32_t tm=91381;int fi=0;
  h.tx=125;h.ty=-1;h.tS=125;h.kind=1;h.phase=G_PASS;h.passStartS=130;h.lastS=0;h.passed=0;
  while(h.phase!=G_DONE&&tm<100000){
   while(fi<11&&esp[fi]-950<=tm){h.onFrame(0,0,0,500,cx2[fi],w2[fi],x,y,0,0,tm);fi++;}
   h.step(x,y,3,tm,want,k);x+=0.0201f*5;tm+=5;
  }
  printf("log7 replay: DONE=%d at x=%.0f cm (red board at about x=243, last seen at x=194)\n",h.phase==G_DONE,x);
  assert(h.phase==G_DONE&&x>243+3&&x<243+25);
 }
 puts("red_leave_test PASS");
}
