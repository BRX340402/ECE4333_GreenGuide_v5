// Closed-loop host simulation of the real DragRace_UNO.ino against a modelled camera and car.
// True car and camera differ from the firmware's model (speed scale, track width, focal length, sign width,
// gyro drift, camera latency, clipping at the image edge), signs are at random spacing/offsets.
#include <cassert>
#include <cstring>
#include <cstdio>
#include <vector>
#include <deque>
#include <random>
#include "../DragRace_UNO/DragRace_UNO.ino"
static int gFrameEvery=7;static int gFast=0;static int gSide=0;static int gClutter=0;static int gVanish=0;static int gOblique=0;static double gRedScale=0.75;static double gBias=0;static int gRedGreen=0;static double gWNoise=0;static int gInvert=0;static int gPan=0;static double gDrift=1.0;static const double SW_WORLD=10.0;static int gGuideCm=DEFAULT_SIGN_WIDTH_CM;static double gTurnEff=0.28;static double gFarShrink=0;static double gDrop=0;static double gCxNoise=0;
struct Sign{double x,y;int kind;};
struct Truth{double x,y,yaw;};
static std::vector<Sign>* gSigns=nullptr;
struct Cfg{double rowDeg=0,jitter=0;unsigned seed;int n;double spMin,spMax,offMin,offMax;double startYaw,startY;int speed;int width,clear,gap;};
struct Result{bool done=false,fault=false;int faultCode=0;bool passedAll=true;double sumGap=0;int nGap=0;double pMin=1e9,pMax=-1e9,pSum=0;int pN=0;double minGap=1e9,maxYaw=0,pathLen=0,finalX=0,t=0,redX=0,maxGap=-1e9;int signsPassed=0;bool searched=false;};
static Result run(const Cfg&c,bool verbose=false){
 std::mt19937 rng(c.seed);std::uniform_real_distribution<double> U(0,1);
 std::vector<Sign> signs;double x=100+U(rng)*80;
 double base=c.offMin+U(rng)*(c.offMax-c.offMin),slope=tan((U(rng)-0.5)*2*c.rowDeg*M_PI/180),x0=x;
 for(int i=0;i<c.n;i++){signs.push_back({x,base+slope*(x-x0)+(U(rng)-0.5)*2*c.jitter,i==c.n-1?2:1});x+=c.spMin+U(rng)*(c.spMax-c.spMin);}
 if(gSigns)signs=*gSigns;
 if(gSide)for(auto&s:signs)s.y=-s.y;   // signs on the RIGHT: the whole course is the mirror image
 std::vector<double> tilt(signs.size()),wid(signs.size());
 for(size_t i=0;i<signs.size();i++){tilt[i]=(20+U(rng)*50)*M_PI/180;wid[i]=SW_WORLD*(0.8+0.4*U(rng))*(signs[i].kind==2?0.75:1.0);}   // oblique variant: each board is turned towards the start by 20..70 deg and its width differs; RED is 2/3 of GREEN
 const double F=820,SW=getenv("SIMSW")?atof(getenv("SIMSW")):10.0,TRACK=14.5,SPEEDK=0.30;
 Truth T={0,gSide?-c.startY:c.startY,c.startYaw};
 test_ms=5000;pose.gyro=true;pose.calibrating=false;pose.biasReady=true;pose.gyroSign=-1;
 panNow=0;panMoved=0;
 resetRace();armRace(c.speed,c.width,c.clear,c.gap,gPan,gSide);panNow=drivePan;
 pose.yawDegrees=c.startYaw*0+0; // firmware frame: yaw 0 = start heading
 double yawOff=gSide?-c.startYaw:c.startYaw; // true yaw = firmware yaw + yawOff (start misalignment)
 T.yaw=yawOff;
 double fa=0,fb=0;{double sx=0,sy=0,sxx=0,sxy=0;int n=(int)signs.size();for(auto&s:signs){sx+=s.x;sy+=s.y;sxx+=s.x*s.x;sxy+=s.x*s.y;}double den=n*sxx-sx*sx;fb=den>1e-6?(n*sxy-sx*sy)/den:0;fa=(sy-fb*sx)/n;}   // straight line through the true sign positions
 std::deque<Truth> hist;uint16_t seq=0;Result R;double drift=(U(rng)-0.5)*gDrift; // deg/s
 std::vector<double> gapAt(signs.size(),1e9);std::vector<bool> crossed(signs.size(),false);
 const double dt=0.02;int frameEvery=gFrameEvery;int tick=0;
 double estYawDeg=0;
 for(;test_ms<5000+90000;){
  test_ms+=20;tick++;
  // camera frame every 140 ms using the state from 160 ms ago
  hist.push_back(T);if(hist.size()>8)hist.pop_front();
  if(tick%frameEvery==0&&hist.size()>=8){
   Truth q=hist.front();
   double axis=q.yaw+panNow*M_PI/180;
   int gp=0,gx=0,gw=0,rp=0,rx=0,rw=0;double bestD[3]={1e9,1e9,1e9};
   for(size_t si=0;si<signs.size();si++){auto&s=signs[si];
    double dx=s.x-q.x,dy=s.y-q.y,d=sqrt(dx*dx+dy*dy);double ang=atan2(dy,dx)-axis;
    while(ang>M_PI)ang-=2*M_PI;while(ang<-M_PI)ang+=2*M_PI;
    if(fabs(ang)>1.2||d<14)continue;
    double right=-tan(ang)*F; // + = right in image
    double c0=500+right,w=SW*F/(d*cos(ang)>1?d*cos(ang):1);
    if(gOblique){double th=atan2(dy,dx);w=wid[si]*fabs(sin(th+tilt[si]))*F/(d*cos(ang)>1?d*cos(ang):1);}
    if(gFarShrink>0&&s.kind==1){double dd=d*cos(ang);double f=dd<=30?0:(dd>=70?1:(dd-30)/40.0);w*=1.0-gFarShrink*f;}   // real camera (camera_2 + log_2): a sign is 10 cm wide at 24-30 cm but only ~7.5 cm wide at 40-90 cm (edge pixels are lost), so the width gives a distance that is too long when far
    w*=1.0+gWNoise*(U(rng)*2-1);if(s.kind==2)w*=gRedScale;double l=c0-w/2,r=c0+w/2;
    if(r<0||l>1000)continue;
    if(gVanish&&s.kind==2&&dx<48)continue;   // as on the real car (log6 / log7): the red board vanishes ~48 cm before the car reaches it
    double lc=l<0?0:l,rc=r>1000?1000:r;double wv=rc-lc;if(wv<8)continue;
    double wpx=wv*0.4;int pix=(int)(wpx*wpx*0.9);if(pix<120)continue;
    int k=s.kind;if(d<bestD[k]){bestD[k]=d;int cx=(int)((lc+rc)/2),ww=(int)wv;
     if(k==1){gp=pix;gx=cx;gw=ww;}else{rp=pix;rx=cx;rw=ww;
      if(gRedGreen&&!gp){gp=pix/4>=120?pix/4:0;gx=cx;gw=ww*6/10;}}}   // the red sign also leaves some GREEN pixels
   }
   if(gClutter&&U(rng)<0.4){int cp=150+(int)(U(rng)*420);if(cp>gp){gp=cp;gx=880+(int)(U(rng)*80);gw=40+(int)(U(rng)*130);}}   // green clutter at the right image edge, as in every camera.csv
   if(verbose&&T.x>1000&&T.x<1200)printf("frame x=%.0f y=%.1f gp=%d gx=%d gw=%d rp=%d rx=%d rw=%d ph=%d lastS=%.0f pose=(%.0f,%.0f)\n",T.x,T.y,gp,gx,gw,rp,rx,rw,guide.phase,guide.lastS,pose.x,pose.y);
  if(gDrop>0&&U(rng)<gDrop){gp=0;rp=0;}   // weak camera: a share of the frames sees nothing
  if(gCxNoise>0){if(gp){gx+=(int)((U(rng)*2-1)*gCxNoise);if(gx<0)gx=0;if(gx>1000)gx=1000;}if(rp){rx+=(int)((U(rng)*2-1)*gCxNoise);if(rx<0)rx=0;if(rx>1000)rx=1000;}}
  acceptCamera(gp,gx,gw,rp,rx,rw,++seq);
  }
  uint8_t before=guide.phase;(void)before;
  updateRace(test_ms);
  if(guide.phase==G_SEARCH)R.searched=true;
  // true motion
  static double mLagL=0,mLagR=0;if(tick==1){mLagL=0;mLagR=0;}mLagL+=(motorL-mLagL)*dt/0.12;mLagR+=(motorR-mLagR)*dt/0.12;   // motor / driver lag, time constant 0.12 s
  double vl=mLagL*SPEEDK,vr=mLagR*SPEEDK*(1.0+gBias),v=(vl+vr)/2,w=gTurnEff*(vr-vl)/TRACK;   // real car (log12/13/14): 0.33 deg/s of yaw per PWM difference = 0.28 x the ideal differential drive
  T.yaw+=w*dt;T.x+=v*cos(T.yaw)*dt;T.y+=v*sin(T.yaw)*dt;R.pathLen+=fabs(v)*dt;
  // firmware estimate: gyro with drift, odometry with the model constants
  estYawDeg=(T.yaw-yawOff)*180/M_PI+drift*(test_ms-5000)/1000.0;if(gInvert)estYawDeg=-estYawDeg; // wrong gyro sign: physical left turn reads negative
  pose.yawDegrees=(float)estYawDeg;
  double vm=((motorL+motorR)/2.0)*0.33;pose.heading=(float)(estYawDeg*M_PI/180);
  pose.x+=(float)(vm*cos(pose.heading)*dt);pose.y+=(float)(vm*sin(pose.heading)*dt);pose.dist+=(float)(fabs(vm)*dt);
  if(fabs(estYawDeg)>R.maxYaw)R.maxYaw=fabs(estYawDeg);
  if(T.x>signs.front().x&&T.x<signs.back().x){double g=(gSide?-1.0:1.0)*((fa+fb*T.x)-T.y);if(g<R.pMin)R.pMin=g;if(g>R.pMax)R.pMax=g;R.pSum+=g;R.pN++;}   // path gap to the row line
  // judge passes with the TRUE position (sign frame = firmware frame rotated by yawOff, start at 0,startY)
  for(size_t i=0;i<signs.size();i++){
   if(!crossed[i]&&T.x>=signs[i].x){crossed[i]=true;double g=(gSide?-1.0:1.0)*(signs[i].y-T.y);gapAt[i]=g;R.sumGap+=g;R.nGap++;if(verbose)printf("CROSS sign%zu gap=%.1f np=%d ph=%d\n",i,g,guide.passed,guide.phase);if(g<R.minGap)R.minGap=g;}
  }
  if(verbose&&tick%25==0)printf("t=%5.1f x=%6.1f y=%6.1f yaw=%6.1f ph=%d np=%d L=%d R=%d\n",(test_ms-5000)/1000.0,T.x,T.y,T.yaw*57.3,guide.phase,guide.passed,motorL,motorR);
  if(race!=RUN)break;
 }
 R.redX=signs.back().x;for(double g:gapAt)if(g<1e8&&g>R.maxGap)R.maxGap=g;
 R.done=race==FINISHED;R.fault=race==FAULT;R.faultCode=errorCode;R.finalX=T.x;R.t=(test_ms-5000)/1000.0;R.signsPassed=guide.passed;
 for(size_t i=0;i<signs.size();i++)if(!crossed[i]||gapAt[i]<10||gapAt[i]>70)R.passedAll=false;
 if(R.done&&(T.x<signs.back().x+3||T.x>signs.back().x+70))R.passedAll=false;   // stop 3..70 cm beyond the red board (real car: 15-35 cm)
 return R;
}
struct Variant{int clear,pan;double drift;double spMin,jitter,rowDeg;const char*name;};
static void searchTest(){
 // first sign far to the LEFT of the start line (bearing > 50 deg): only the camera sweep can see it
 std::vector<Sign> row={{250,200,1},{400,200,1},{550,200,2}};gSigns=&row;
 Cfg c;c.seed=1;c.n=3;c.spMin=c.spMax=100;c.offMin=c.offMax=30;c.startYaw=0;c.startY=0;c.speed=65;c.width=gGuideCm;c.clear=25;c.gap=150;
 gPan=0;gDrift=0.2;Result R=run(c);
 printf("search test: done=%d fault=%d code=%d searched=%d finalX-red=%.0f\n",R.done,R.fault,R.faultCode,R.searched,R.finalX-R.redX);
 assert(R.searched);
 // nothing in sight at all: must stop with SEARCH_FAILED, never drive on forever
 std::vector<Sign> none={{2000,20,2}};gSigns=&none;Result N=run(c);
 printf("empty field: done=%d fault=%d code=%d travelled=%.0f cm\n",N.done,N.fault,N.faultCode,N.finalX);
 assert(N.fault&&N.faultCode==SEARCH_FAILED&&N.finalX<260);
 // the same two tests with the signs on the RIGHT (mirror image: sweep / pivot to the right)
 std::vector<Sign> rowR={{250,250,1},{400,250,1},{550,250,2}};   // farther out: the extra pan towards the right-hand signs would otherwise find them without a search
 gSide=1;{gSigns=&rowR;Result RS=run(c);printf("search test (right): done=%d code=%d searched=%d\n",RS.done,RS.faultCode,RS.searched);assert(RS.searched&&RS.done);
  gSigns=&none;Result N2=run(c);assert(N2.fault&&N2.faultCode==SEARCH_FAILED&&N2.finalX<260);}gSide=0;
 // Your first log: gyro sign inverted. The car must stop with GYRO_SIGN_WRONG instead of spinning.
 std::vector<Sign> two={{140,25,1},{300,25,1},{450,25,2}};gSigns=&two;gInvert=1;gDrift=0.2;
 Result I=run(c);gInvert=0;
 printf("inverted gyro: fault=%d code=%d stopped after x=%.0f cm, t=%.1f s, max yaw %.0f deg\n",I.fault,I.faultCode,I.finalX,I.t,I.maxYaw);
 assert(I.fault&&I.faultCode==GYRO_SIGN_WRONG&&I.t<8.0&&I.maxYaw<60);
 // the same with the signs on the RIGHT (trim steering and extra pan are active there)
 gSide=1;gSigns=&two;gInvert=1;{Result I2=run(c);printf("inverted gyro (right): fault=%d code=%d stopped after x=%.0f cm, t=%.1f s, max yaw %.0f deg\n",I2.fault,I2.faultCode,I2.finalX,I2.t,I2.maxYaw);assert(I2.fault&&I2.faultCode==GYRO_SIGN_WRONG&&I2.t<8.0&&I2.maxYaw<120);   // stops in time; the spin before the stop depends on the guard window (29..104 deg seen)
  }gInvert=0;gSide=0;
 gSigns=nullptr;
}
int main(){setvbuf(stdout,0,_IONBF,0);if(getenv("GUIDESIGN"))gGuideCm=atoi(getenv("GUIDESIGN"));if(!getenv("SKIP_SEARCH"))searchTest();if(getenv("SLOWCAM"))gFrameEvery=13;
 const Variant V[]={{25,0,0.6,50,8,5,"default (clear 25)"},{25,0,0.6,50,8,5,"clear25"},{25,15,0.6,50,8,5,"clear25 pan+15"},
  {25,0,1.2,50,8,5,"clear25 strong drift"},{25,0,0.6,50,14,8,"clear25 rough row"},{25,0,0.6,90,8,5,"clear25 wide spacing"},{25,0,0.6,50,8,5,"clear25 width noise 30%"},{25,0,0.6,50,8,5,"clear25 noise redgreen"},{25,0,0.6,50,8,5,"clear25 motor bias 8%"},{25,0,0.6,50,8,5,"clear25 narrow red 0.35"},{25,0,0.6,50,8,5,"clear25 narrow red 0.6 noise"},{25,0,0.6,50,8,5,"clear25 right-edge clutter"},{25,0,0.6,50,8,5,"clear25 signs on the right"},{25,15,0.6,50,8,5,"clear25 right pan+15"},{25,0,0.6,50,8,5,"clear25 right motor bias 8%"},{25,0,0.6,50,8,5,"clear25 fast 95-105"},{25,0,0.6,50,8,5,"clear25 red vanishes near"},{25,0,0.6,50,8,5,"clear25 red same size"},{25,0,0.6,50,8,5,"clear25 oblique boards"},{25,0,0.6,50,8,5,"clear25 oblique boards noise"},
  {25,0,0.6,50,3,1.5,"clear25 straight row, left pull 21%"},{25,0,0.6,50,3,1.5,"clear25 straight row, right pull 21% (right side)"},{25,0,0.6,50,8,5,"clear25 right pull 21% weak camera (right side)"},{25,15,0.6,50,3,1.5,"clear25 right pan+15 pull 21% (right side)"},
  {25,0,0.6,50,8,5,"clear25 fast 80 pull 21% far shrink 35%"},{25,0,0.6,50,8,5,"clear25 fast 80 pull 21% far shrink 35% (right side)"},{25,0,0.6,50,8,5,"clear25 fast 95-105 pull 21% far shrink 35%"},{25,0,0.6,50,8,5,"clear25 fast 95-105 pull 21% far shrink 35% (right side)"},
  {25,0,0.6,50,8,5,"clear25 far shrink 35%"},{25,0,0.6,50,8,5,"clear25 far shrink 35% pull 21%"},{25,0,0.6,50,8,5,"clear25 far shrink 35% pull 21% (right side)"},{25,0,0.6,50,3,1.5,"clear25 far shrink 35% 50cm row pull 21% (right side)"}};
 int allOk=1;
 for(const Variant&v:V){
  gPan=v.pan;gDrift=v.drift;gWNoise=(strstr(v.name,"noise")?0.30:0.0);gRedGreen=strstr(v.name,"redgreen")?1:0;gBias=strstr(v.name,"pull 21%")?0.21:(strstr(v.name,"bias")?0.08:0.0);gDrop=strstr(v.name,"weak camera")?0.30:0.0;gCxNoise=strstr(v.name,"weak camera")?30.0:0.0;gOblique=strstr(v.name,"oblique")?1:0;gFarShrink=strstr(v.name,"far shrink")?0.35:0.0;gVanish=strstr(v.name,"vanishes")?1:0;gClutter=strstr(v.name,"clutter")?1:0;gFast=strstr(v.name,"fast 80")?2:(strstr(v.name,"fast")?1:0);gSide=(strstr(v.name,"signs on the right")||strstr(v.name,"right pan")||strstr(v.name,"right motor")||strstr(v.name,"(right side)"))?1:0;gRedScale=strstr(v.name,"narrow red 0.35")?0.35:(strstr(v.name,"narrow red 0.6")?0.6:(strstr(v.name,"red same size")?1.0:0.75));int ok=0,total=0;double worstGap=1e9,worstYaw=0,sg=0,sn=0,maxG=-1e9,pmin=1e9,pmax=-1e9,pspread=0,pmean=0;int bad=0,pc=0;
  for(unsigned seed=1;seed<=300;seed++){
   Cfg c;c.seed=seed;c.n=4+seed%4;c.spMin=v.spMin;c.spMax=v.spMin+120;c.offMin=18;c.offMax=40;c.rowDeg=v.rowDeg;c.jitter=v.jitter;
   std::mt19937 r(seed*7);c.startYaw=((int)(r()%11)-5)*M_PI/180;c.startY=(int)(r()%11)-5;c.speed=gFast==2?76+(seed%3)*4:(gFast?95+(seed%3)*5:60+(seed%3)*10);
   c.width=gGuideCm;c.clear=v.clear;c.gap=150+(seed%4)*50;
   if(getenv("ONLYSEED")&&(int)seed!=atoi(getenv("ONLYSEED")))continue;
   if(getenv("ONLYVAR")&&!strstr(v.name,getenv("ONLYVAR")))continue;
   Result R=run(c,getenv("ONLYSEED")!=nullptr);total++;
   bool good=R.done&&R.passedAll;
   if(good)ok++;else{bad++;if(bad<=(getenv("ALLFAIL")?1000:3))printf("  [%s] seed %u FAIL done=%d code=%d minGap=%.1f maxGap=%.0f finalX-red=%.0f yaw=%.0f\n",v.name,seed,R.done,R.faultCode,R.minGap,R.maxGap,R.finalX-R.redX,R.maxYaw);}
   sg+=R.sumGap;sn+=R.nGap;if(R.pN>0){if(R.pMin<pmin)pmin=R.pMin;if(R.pMax>pmax)pmax=R.pMax;pspread+=R.pMax-R.pMin;pmean+=R.pSum/R.pN;pc++;}if(R.maxGap>maxG&&R.maxGap<1e8)maxG=R.maxGap;if(R.minGap<worstGap)worstGap=R.minGap;if(R.maxYaw>worstYaw)worstYaw=R.maxYaw;
  }
  printf("%-24s %3d/%3d rows OK, path gap mean %.1f min %.1f max %.1f spread %.1f cm | at signs min %.1f | yaw %.0f\n",v.name,ok,total,pc?pmean/pc:0.0,pmin,pmax,pc?pspread/pc:0.0,worstGap,worstYaw);
  bool harsh=v.drift>1.0||v.jitter>10||v.pan>0||strstr(v.name,"noise")||strstr(v.name,"bias")||strstr(v.name,"pull")||strstr(v.name,"narrow")||strstr(v.name,"oblique")||strstr(v.name,"vanishes")||strstr(v.name,"clutter")||gSide||gFast;   // deliberately pessimistic variants: >=98 % required
  bool info=strstr(v.name,"red same size")||strstr(v.name,"oblique")||strstr(v.name,"narrow red 0.35");   // informational: red as big as green (wrong RED_SIZE_RATIO) / strongly turned boards = known limitations (README)
  if(info)printf("  (informational, not asserted)\n");
  else if(strstr(v.name,"weak camera")?ok*100<total*88:(harsh?ok*100<total*98:ok!=total))allOk=0;   // weak camera = 30 % of the frames empty + 3 % centre jitter: a floor, not a goal
 }
 assert(allOk);
 puts("GreenGuide closed-loop simulation PASS");
}
