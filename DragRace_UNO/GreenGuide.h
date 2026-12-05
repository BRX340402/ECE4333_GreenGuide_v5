#pragma once
#include <stdint.h>
#include <math.h>
#include "MapConfig.h"
// Host-testable guidance for a row of GREEN signs ending with a RED sign.
// World frame: x forward at start, y to the left, angles in degrees, + = left (same as PoseEstimate).
// Lane direction = heading at the start. "s" is the position along the lane (cm).
//   SEEK     straight on the lane heading, waiting for a sign in view
//   APPROACH aim at a fixed point beside the sign (sign position + clearance to its RIGHT).
//            The aim point is stored in the world, so the car cannot spiral around the sign.
//   PASS     gyro-locked straight run on the lane heading until the whole car is beyond the sign.
//            The sign is not looked at any more.
//   SEARCH   (main sketch) stopped: camera sweep, then a slow turn of the car.
//   DONE     the RED sign has been passed
enum GuidePhase:uint8_t { G_SEEK=0, G_APPROACH=1, G_PASS=2, G_SEARCH=3, G_DONE=4 };
struct GreenGuide {
 int signCm=DEFAULT_SIGN_WIDTH_CM,clearCm=DEFAULT_CLEAR_CM,gapCm=DEFAULT_MAX_GAP_CM;
 uint8_t phase=G_SEEK,passed=0,kind=0;      // kind of the current target: 0 none, 1 green, 2 red
 float laneDeg=0,laneC=1,laneS=0;           // cos / sin of the lane heading
 float tx=0,ty=0,tS=0;                       // target sign position and its s
 float lastS=-1e6f,seekS=0,passStartS=0;     // s of last passed sign, s where SEEK began / PASS began
 uint32_t targetAt=0;
 uint32_t rLastAt=0;int rLastCx=0,rLastW=0;uint8_t rN=0;float rLastS=0;bool redGone=false;   // last red sightings (independent of the distance estimate)
 SideTune tune=SIDE_TUNE[0];                  // numbers of the side the signs stand on (setSide)
 float lineCross=0;                           // sideways position (left +) the car holds in SEEK / PASS
 float px=0,py=0;bool havePrev=false;           // estimated position of the last passed sign
 float gwPrev=0;uint32_t gwAt=0;
 uint32_t guardAt=0;int8_t guardDir=0;bool guardOn=false;   // a sign is in the car's path: steer away (see onFrame / step)
 int8_t peek=0;uint32_t peekAt=0;            // a blob cut by the image edge: -1 right edge, +1 left edge
 void setSide(uint8_t right){tune=SIDE_TUNE[right?1:0];}
 void begin(float yawDeg,float x,float y){
  phase=G_SEEK;passed=0;kind=0;laneDeg=yawDeg;
  laneC=cosf(yawDeg*0.0174533f);laneS=sinf(yawDeg*0.0174533f);
  lastS=-1e6f;peek=0;havePrev=false;seekS=along(x,y);lineCross=cross(x,y);
  for(uint8_t k=0;k<3;k++)kn[k]=0;
  rN=0;redGone=false;guardOn=false;guardAt=0;guardDir=0;gwPrev=0;
 }
 float along(float x,float y)const{return x*laneC+y*laneS;}
 float cross(float x,float y)const{return -x*laneS+y*laneC;}   // sideways distance from the lane through the origin, left +
 static float wrap(float a){while(a>180)a-=360;while(a<-180)a+=360;return a;}
 // Direction of the blob relative to the CAR heading (+ = left): pan - bearing in the image. Signs are on the left.
 static bool clutterRight(int cxPm,float panDeg){float a=atanf(((float)cxPm-500.0f)/FOCAL_PM)*57.29578f;return panDeg-a<-MAX_SIGN_RIGHT_DEG;}
 // Convert one blob (centre cx permille, width wpm permille) to a sign position.
 bool locate(int cxPm,int wPm,float x,float y,float yawDeg,float panDeg,uint8_t k,float &sx,float &sy,float &d)const{
  if(wPm<8||clutterRight(cxPm,panDeg)||cxPm-wPm/2<15||cxPm+wPm/2>985)return false;   // signs stand on the LEFT: a blob far right of the car heading is clutter (cx 880-960 in every camera.csv) // too small, or cut by the image edge: width and centre unreliable
  float a=atanf(((float)cxPm-500.0f)/FOCAL_PM)*57.29578f;      // + = right of the camera axis
  float th=(yawDeg+panDeg-a)*0.0174533f;
  d=signCm*(k==2?RED_SIZE_RATIO:GREEN_WIDTH_K)*FOCAL_PM/(float)wPm;   // the RED board is smaller than a GREEN one
  if(d<12)d=12;else if(d>300)d=300;
  sx=x+d*cosf(th);sy=y+d*sinf(th);return true;
 }
 // Two estimates of the same sign differ more at long range (the width in pixels is coarse): allow 45 % of the distance.
 static float sameRadius(float d){float r=0.45f*d;return r<SAME_SIGN_CM?SAME_SIGN_CM:r;}
 // Candidate signs seen but not yet the target: index 1 = GREEN, 2 = RED. Estimates are kept in the world
 // frame, so a sign that has left the camera view (or is cut by its edge) is not forgotten.
 float kx[3]={0,0,0},ky[3]={0,0,0},kd[3]={0,0,0};uint8_t kn[3]={0,0,0};float tD=0; // kd/tD: viewing distance of the stored estimate (closer = more accurate)
 void candUpdate(uint8_t k,float sx,float sy,float d){
  float dx=sx-kx[k],dy=sy-ky[k];
  float r=sameRadius(d>kd[k]?d:kd[k]);
  if(kn[k]&&dx*dx+dy*dy<r*r){
   float w=d<=kd[k]?0.6f:0.25f;                 // a closer view counts more; every frame is averaged in
   kx[k]+=w*dx;ky[k]+=w*dy;if(d<kd[k])kd[k]=d;
   if(kn[k]<3)kn[k]++;
  }else{kx[k]=sx;ky[k]=sy;kd[k]=d;kn[k]=1;}
 }
 // Nearest confirmed candidate beyond the last passed sign (RED wins a tie). 0 = none.
 uint8_t pick(float floorS){
  uint8_t bk=0;float best=1e9f;
  for(uint8_t k=1;k<=2;k++){
   if(kn[k]<2)continue;
   float s=along(kx[k],ky[k]);
   if(s<floorS+MIN_NEXT_CM){kn[k]=0;continue;}
   if(s<best||(k==2&&s<best+25.0f)){best=s;bk=k;}   // a RED within 25 cm of a GREEN estimate is the same (red) sign
  }
  return bk;
 }
 // Far-range estimates of a sign in a straight row: limit the sideways step from the previous sign (see MapConfig ROW_*).
 void rowClamp(float &sx,float &sy)const{
  if(!havePrev)return;
  float ds=along(sx,sy)-along(px,py);if(ds<0)ds=0;
  float lim=ROW_BASE_CM+ROW_SLOPE*ds,d=cross(sx,sy)-cross(px,py),over=d>lim?d-lim:(d<-lim?d+lim:0.0f);
  if(over!=0.0f){sx+=over*laneS;sy-=over*laneC;}   // move back along the sideways direction (-laneS, laneC)
 }
 void takeTarget(uint8_t k,uint32_t now){tx=kx[k];ty=ky[k];rowClamp(tx,ty);tD=kd[k];tS=along(tx,ty);kind=k;targetAt=now;kn[k]=0;phase=G_APPROACH;}
 // One camera result: green blob (gp>0 = seen) and red blob. Pose at the time of the frame.
 void onFrame(int gp,int gx,int gw,int rp,int rx,int rw,float x,float y,float yawDeg,float panDeg,uint32_t now){
  if(phase==G_DONE)return;
  bool clipped=false,any=false;
  for(uint8_t k=1;k<=2;k++){
   int p=k==1?gp:rp,c=k==1?gx:rx,w=k==1?gw:rw;float sx,sy,dist;
   if(p<=0)continue;
   if(k==2&&w>=8&&!clutterRight(c,panDeg)){if(rN==0||(uint32_t)(now-rLastAt)>600)rN=0;if(rN<250)rN++;rLastAt=now;rLastCx=c;rLastW=w;rLastS=along(x,y);}
   if(!locate(c,w,x,y,yawDeg,panDeg,k,sx,sy,dist)){if(p>=250&&c<500)clipped=true;continue;}   // only a big blob cut by the LEFT edge is worth a look
   float s=along(sx,sy);
   if(s<lastS+MIN_NEXT_CM)continue;                 // a sign that was already passed (or is behind)
   any=true;
   {  // a sign close to the car's path: whatever the stored estimate says, do not drive into it
    float brg=panDeg-atanf(((float)c-500.0f)/FOCAL_PM)*57.29578f;      // direction of the blob relative to the car heading, + = left
    float lat=dist*sinf(brg*0.0174533f);
    bool inPath=dist<GUARD_TRACK_CM&&lat>-GUARD_HALF_CM&&lat<GUARD_HALF_CM&&brg>-60.0f&&brg<60.0f;
    if(inPath){   // a real sign that is being approached keeps GROWING; merged blobs of a row 50 cm apart (log16, first frames) do not
     if(dist<GUARD_RANGE_CM&&(dist<GUARD_SURE_CM||(gwPrev>0&&(uint32_t)(now-gwAt)<900&&(float)w>=gwPrev*GUARD_GROW_K))){guardOn=true;guardAt=now;guardDir=lat>-GUARD_DEAD_CM?-1:1;}   // left or dead ahead: turn right, away from the row; clearly on the right: turn left
     gwPrev=(float)w;gwAt=now;
    }else gwPrev=0;
   }
   if(phase==G_APPROACH||phase==G_PASS){
    float dx=sx-tx,dy=sy-ty;
    float rr=sameRadius(dist>tD?dist:tD);
    if(phase==G_APPROACH&&k==2&&kind==1&&dx*dx+dy*dy<rr*rr){kind=2;tx+=0.5f*dx;ty+=0.5f*dy;tS=along(tx,ty);continue;}   // the 'green' target also shows red: it is the RED sign
    if(s>=tS+MIN_NEXT_CM+13.0f&&!(k==kind&&dx*dx+dy*dy<rr*rr))candUpdate(k,sx,sy,dist); // the NEXT sign
    else if(phase==G_APPROACH){
     bool nearView=dist<NEAR_CM&&dist>NEAR_MIN_CM;
     if(along(x,y)-tS>-25.0f&&!nearView)continue;   // very close: the sign is a poor range cue, keep the stored point (a view at 20-70 cm is not poor: it overrides the far-range estimate)
     if(k==kind&&dx*dx+dy*dy<rr*rr){float w=dist<=tD?0.6f:0.25f;if(nearView)w=0.8f;tx+=w*dx;ty+=w*dy;if(!nearView)rowClamp(tx,ty);if(dist<tD)tD=dist;tS=along(tx,ty);targetAt=now;}   // average, closer views count more
     else if(s<tS-15.0f&&dist<tD){candUpdate(k,sx,sy,dist);if(kn[k]>=2&&along(kx[k],ky[k])<tS-15.0f)takeTarget(k,now);}   // a nearer sign came into view: only after 2 consistent frames, never from one blob
    }
   }else candUpdate(k,sx,sy,dist);
  }
  if(clipped&&!any&&phase==G_SEEK){peek=1;peekAt=now;}   // a sign is just outside the view: SEEK will turn towards it
  if(phase==G_SEEK||phase==G_SEARCH){uint8_t k=pick(lastS);if(k)takeTarget(k,now);}
 }
 // Output: desired heading (deg) and a speed factor 0..1. Call every loop while driving.
 void step(float x,float y,float yawDeg,uint32_t millis32,float &wantDeg,float &speedK){
  float s=along(x,y);wantDeg=laneDeg;speedK=1.0f;
  // RED was seen for a while on the left, big enough to be near, and then VANISHED while it was still well inside
  // the image (not leaving over the left edge): the car is next to it. This does not depend on the width-based
  // distance, which was far off for the red sign in your camera1.csv / log2.csv run.
  if(rN>=3&&rLastW>=tune.redMinW&&rLastCx<450&&rLastCx-rLastW/2>=tune.redEdgeMin&&(uint32_t)(millis32-rLastAt)>=900&&
     (phase==G_SEEK||phase==G_APPROACH||phase==G_PASS)){
   tS=rLastS+tune.redAheadCm;redGone=true;   // measured on the real car: the red board is about 60-75 cm ahead where it vanishes
   if(phase!=G_PASS)passStartS=s;
   kind=2;phase=G_PASS;rN=0;
  }
  if(phase==G_SEEK){
   if(s-seekS>gapCm){phase=G_SEARCH;}
   if(peek&&(uint32_t)(millis32-peekAt)<500)wantDeg=laneDeg+15.0f*peek;   // turn towards a sign cut by the image edge
  }else if(phase==G_APPROACH){
   float rx=laneS,ry=-laneC;                          // unit vector to the RIGHT of the lane
   float cl=clearCm+tune.clearAdd;float ax=tx+cl*rx,ay=ty+cl*ry;           // aim point beside the sign
   float dx=ax-x,dy=ay-y,dT=sqrtf(dx*dx+dy*dy);
   float ang=atan2f(dy,dx)*57.29578f;
   float w=dT/30.0f;if(w>1)w=1;                       // close to the aim point: blend to the lane heading
   float dv=wrap(ang-laneDeg)*w,dm=kind==2?tune.devMaxRed:tune.devMax;if(dv>dm)dv=dm;else if(dv<-dm)dv=-dm;
   wantDeg=laneDeg+dv;
   if(s-tS>=-PASS_SWITCH_CM||dT<8.0f){
    phase=G_PASS;passStartS=s;
    if(havePrev&&tune.laneLearn>0.0f){ // the row itself defines the lane: cancels slow gyro drift (smoothed, limited)
     float ex=tx-px,ey=ty-py;
     if(ex*ex+ey*ey>50.0f*50.0f){
      float dir=atan2f(ey,ex)*57.29578f,dl=wrap(dir-laneDeg);
      if(dl>25)dl=25;else if(dl<-25)dl=-25;
      laneDeg=wrap(laneDeg+tune.laneLearn*dl);laneC=cosf(laneDeg*0.0174533f);laneS=sinf(laneDeg*0.0174533f);
     }
    }
    lineCross=cross(x,y);                             // hold the sideways position the car has now (not the biased aim estimate)
   }
  }else if(phase==G_PASS){
   if(s-tS>=(kind==2?(redGone?RED_VANISH_MARGIN_CM:RED_PASS_MARGIN_CM):PASS_MARGIN_CM)||s-passStartS>PASS_LIMIT_CM){
    if(kind==2){phase=G_DONE;}
    else{
     lastS=tS>lastS?tS:lastS;passed++;seekS=s;px=tx;py=ty;havePrev=true;
     uint8_t k=pick(lastS);
     if(k)takeTarget(k,0);                          // next sign already seen during the pass
     else{kind=0;phase=G_SEEK;}
    }
   }
  }
  if(phase==G_SEEK||phase==G_PASS){
   float c=tune.lineGain*(lineCross-cross(x,y));
   if(c>tune.lineMax)c=tune.lineMax;else if(c<-tune.lineMax)c=-tune.lineMax;
   wantDeg+=c;
   if(phase==G_SEEK&&peek&&(uint32_t)(millis32-peekAt)<500)wantDeg=laneDeg+15.0f*peek;   // the sign is cut by the image edge: turn towards it
  }
  bool guardNow=guardOn&&(uint32_t)(millis32-guardAt)<GUARD_HOLD_MS&&phase!=G_DONE&&phase!=G_SEARCH;
  if(guardNow){float g=GUARD_TURN_DEG*guardDir;if(g>GUARD_MAX_DEV_DEG)g=GUARD_MAX_DEV_DEG;else if(g<-GUARD_MAX_DEV_DEG)g=-GUARD_MAX_DEV_DEG;wantDeg=wrap(laneDeg+g);}else guardOn=false;   // relative to the LANE, not to the current yaw: a yaw-relative target kept turning (log16: -54 deg, 30 cm too far out)
  float e=wrap(wantDeg-yawDeg);float ae=e<0?-e:e;
  speedK=ae>=75.0f?0.0f:1.0f-ae/90.0f;               // slow down / pivot when far off the wanted heading
  if(speedK<0)speedK=0;
  if(kind==2&&(phase==G_APPROACH||phase==G_PASS))speedK*=RED_SPEED_K;
  if(guardNow&&speedK>GUARD_SPEED_K)speedK=GUARD_SPEED_K;
 }
};
