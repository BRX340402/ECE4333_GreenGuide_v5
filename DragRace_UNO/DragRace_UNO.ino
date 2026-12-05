#include <Arduino.h>
#include <avr/pgmspace.h>
#include "MapConfig.h"
#include "Hardware.h"        // copied from your tested Elegoo Test23 hardware map
#include "IntegerCommand.h"  // reused bounded integer-only JSON parser
#include "PoseEstimate.h"    // reused MPU6050 + PWM odometry estimator
#include "PanServo.h"        // reused Timer1 servo (camera pan for the search)
#include "LinkTx.h"          // small AVR-safe integer JSON formatter
#include "GreenGuide.h"      // NEW: pass each GREEN sign on its right, finish after the RED sign

// v5: a row of GREEN signs, the last one RED. No ultrasonic, no black line, no STOP-sign AI.
// The car keeps the signs on its LEFT, passes each one on a gyro-locked straight line, then looks for the next.

enum RaceState:uint8_t { IDLE=0, RUN=1, FINISHED=2, FAULT=3 };
enum Fault:uint8_t { OK=0, CAMERA_TIMEOUT=1, GYRO_MISSING=2, RACE_TIMEOUT=3, OPERATOR_STOP=4, SEARCH_FAILED=5, GYRO_SIGN_WRONG=6 };

PoseEstimate pose;
GreenGuide guide;
RaceState race=IDLE;
Fault errorCode=OK;
uint16_t lastColorSeq=65535;
int8_t lastColor=0; // bit0 green seen, bit1 red seen (last camera frame)
int cruise=DEFAULT_CRUISE_PWM;
int8_t drivePan=0; // camera pan while driving (deg, + = look left), set by the web page
float mir=1.0f;    // +1: the signs stand on the LEFT of the car (default); -1: on the RIGHT. The guidance always works in a LEFT world:
                   // for the right side the world is mirrored (y, yaw, pan, image x) on the way in and the wanted heading on the way out.
int motorL=0,motorR=0;
uint32_t lastCameraAt=0,raceAt=0;
uint32_t lastSampleAt=0,lastStatusAt=0,stoppedMotorsAt=0;
uint16_t logDrops=0;
// gyro direction check: yaw turned by the wheel commands (model) vs yaw measured by the gyro, per 1 s window
bool gyroVerified=false; // set once the gyro has answered a commanded turn in the right direction (a wrong gyro sign must never wind the integral up)
float headI=0;uint32_t headAt=0; // heading integral (PWM) and its time stamp
uint32_t chkAt=0,chkLast=0;float chkModel=0,chkGyro=0;
// search (camera sweep, then a slow turn of the car)
static const int8_t SWEEP[5]={0,35,-35,55,-55};
uint8_t searchStep=0;uint32_t searchAt=0;float searchYaw0=0;

void outputMotors(int l,int r){
 l=constrain(l,-DRIVE_LIMIT,DRIVE_LIMIT);
 r=constrain(r,-DRIVE_LIMIT,DRIVE_LIMIT);
 digitalWrite(MOTOR_STBY,l||r?HIGH:LOW);
 digitalWrite(MOTOR_LEFT_DIR,l>=0?HIGH:LOW);
 digitalWrite(MOTOR_RIGHT_DIR,r>=0?HIGH:LOW);
 analogWrite(MOTOR_LEFT_PWM,abs(l));analogWrite(MOTOR_RIGHT_PWM,abs(r));
 if(!(l||r)&&(motorL||motorR))stoppedMotorsAt=millis();
 motorL=l;motorR=r;
}
void stopWith(Fault code){
 outputMotors(0,0);errorCode=code;
 race=code==OK?FINISHED:FAULT;
 panSet(0);
}
void resetRace(){
 outputMotors(0,0);race=IDLE;errorCode=OK;
 lastColorSeq=65535;lastColor=0;panSet(0);
}
void armRace(int speed,int signCm,int clearCm,int gapCm,int pan,int side){
 resetRace();pose.zero(millis());
 mir=side?-1.0f:1.0f;
 cruise=constrain(speed,45,MAX_TRIAL_PWM);drivePan=(int8_t)(pan*(int)mir);   // pan: + = towards the signs
 guide.signCm=signCm;guide.clearCm=clearCm;guide.gapCm=gapCm;
 guide.begin(0,0,0);
 lastCameraAt=millis();raceAt=millis();
 chkAt=chkLast=millis();chkModel=0;chkGyro=pose.yawDegrees;
 headI=MOTOR_BIAS_PRIOR_PWM;headAt=millis();gyroVerified=false;

 race=RUN;panSet(drivePan); // the web START button is the only start signal
}
void acceptCamera(int gp,int gx,int gw,int rp,int rx,int rw,uint16_t seq){
 if(seq==lastColorSeq)return;
 lastColorSeq=seq;lastCameraAt=millis();
 lastColor=(gp>0?1:0)|(rp>0?2:0);
 if(race!=RUN)return;
 if(uint32_t(millis()-panMoved)<FOLLOW_PAN_SETTLE_MS)return; // image taken while the camera was moving
 if(mir<0){if(gp>0)gx=1000-gx;if(rp>0)rx=1000-rx;}   // right side: mirror the image
 guide.onFrame(gp,gx,gw,rp,rx,rw,pose.x,pose.y*mir,pose.yawDegrees*mir,(float)panNow*mir,millis());
}

// Bounded UART input. This sketch intentionally has no ArduinoJson dependency.
char rx[95];uint8_t rxLen=0;bool rxOpen=false;
void readCommands(){
 uint8_t budget=80;
 while(budget--&&Serial.available()){
  char c=(char)Serial.read();
  if(c=='{'){rxOpen=true;rxLen=0;}
  if(!rxOpen)continue;
  if(rxLen>=sizeof(rx)-1){rxOpen=false;continue;}
  rx[rxLen++]=c;
  if(c!='}')continue;
  rx[rxLen]=0;rxOpen=false;
  IntegerCommand d;if(!d.begin(rx))continue;
  int n=(int)(long)d[PSTR("N")];
  if(n==100){resetRace();continue;}
  if(n==101){
   if(race!=IDLE)continue; // STOP first; never silently restart in motion
   int s=(int)d[PSTR("S")].orDefault(DEFAULT_CRUISE_PWM);
   int w=(int)d[PSTR("W")].orDefault(DEFAULT_SIGN_WIDTH_CM);
   int cl=(int)d[PSTR("C")].orDefault(DEFAULT_CLEAR_CM);
   int g=(int)d[PSTR("M")].orDefault(DEFAULT_MAX_GAP_CM);
   int pn=(int)d[PSTR("P")].orDefault(0);
   int sd=(int)d[PSTR("D")].orDefault(0);
   if(s<45||s>MAX_TRIAL_PWM||w<3||w>40||cl<5||cl>60||g<40||g>400||pn<-30||pn>45||sd<0||sd>1||!pose.gyro||pose.calibrating)continue;
   armRace(s,w,cl,g,pn,sd);
  }else if(n==206){ // gyro direction: GS 1 = left turn gives + yaw, 0 = the opposite
   if(race==IDLE&&d[PSTR("GS")].isInt16()){pose.gyroSign=(long)d[PSTR("GS")]?1.0f:-1.0f;}
  }else if(n==213){ // 1 = zero heading and position, 2 = re-measure gyro bias (1 s, car must stand still) then zero
   int z=(int)d[PSTR("D")].orDefault(0);
   if(race==IDLE&&!pose.calibrating){if(z==1)pose.zero(millis());else if(z==2)pose.startRecal(millis());}
  }else if(n==261){
   if(!d[PSTR("Q")].isUInt16()||!d[PSTR("GP")].isInt16()||!d[PSTR("GX")].isInt16()||!d[PSTR("GW")].isInt16()||
      !d[PSTR("RP")].isInt16()||!d[PSTR("RX")].isInt16()||!d[PSTR("RW")].isInt16())continue;
   int gp=(int)(long)d[PSTR("GP")],gx=(int)(long)d[PSTR("GX")],gw=(int)(long)d[PSTR("GW")];
   int rp=(int)(long)d[PSTR("RP")],rxx=(int)(long)d[PSTR("RX")],rw=(int)(long)d[PSTR("RW")];
   if(gp<0||rp<0||gx<0||gx>1000||rxx<0||rxx>1000||gw<0||gw>1000||rw<0||rw>1000)continue;
   acceptCamera(gp,gx,gw,rp,rxx,rw,(uint16_t)(long)d[PSTR("Q")]);
  }
 }
}
void startSearch(uint32_t now){
 outputMotors(0,0);searchStep=0;searchAt=now;panSet((int8_t)(SWEEP[0]*(int)mir));
}
// Search: stand still, sweep the camera, then turn the car slowly to the left. Frames are accepted by acceptCamera().
void runSearch(uint32_t now){
 if(searchStep<5){
  outputMotors(0,0);
  if(uint32_t(now-searchAt)>=900){
   searchStep++;searchAt=now;
   if(searchStep<5)panSet((int8_t)(SWEEP[searchStep]*(int)mir));
   else{panSet(drivePan);searchYaw0=pose.yawDegrees;}
  }
 }else{
  if((pose.yawDegrees-searchYaw0)*mir>=200.0f){stopWith(SEARCH_FAILED);return;}
  outputMotors((int)(-45*mir),(int)(45*mir)); // slow pivot towards the signs' side
 }
}
void updateRace(uint32_t now){
 if(race!=RUN){outputMotors(0,0);return;}
 if(!pose.gyro||pose.calibrating){stopWith(GYRO_MISSING);return;}
 if(uint32_t(now-lastCameraAt)>CAMERA_STALE_MS){stopWith(CAMERA_TIMEOUT);return;}
 if(uint32_t(now-raceAt)>RACE_TIMEOUT_MS){stopWith(RACE_TIMEOUT);return;}
 // The wheel commands turn the car one way; the gyro must report the same direction. A wrong gyro sign makes the
 // heading controller push the wrong way and the car spins, so stop instead.
 chkModel+=(float)(motorR-motorL)*(LEFT_CM_S_PER_PWM/TRACK_WIDTH_CM*57.2958f)*(float)(now-chkLast)*0.001f;chkLast=now;
 if(uint32_t(now-chkAt)>=1000){
  float gd=pose.yawDegrees-chkGyro;
  if(fabs(chkModel)>20.0f&&fabs(gd)>6.0f&&((chkModel>0)!=(gd>0))){stopWith(GYRO_SIGN_WRONG);return;}
  if(fabs(chkModel)>12.0f&&fabs(gd)>3.0f&&((chkModel>0)==(gd>0)))gyroVerified=true;
  chkAt=now;chkModel=0;chkGyro=pose.yawDegrees;
 }
 if(guide.phase==G_SEARCH){runSearch(now);return;} // a found sign (acceptCamera) leaves SEARCH
 float want,k;
 uint8_t was=guide.phase;
 guide.step(pose.x,pose.y*mir,pose.yawDegrees*mir,now,want,k);want*=mir;
 if(guide.phase==G_DONE){stopWith(OK);return;} // RED sign passed: stop
 if(guide.phase==G_SEARCH&&was!=G_SEARCH){startSearch(now);return;}
 panSet(drivePan);
 float err=GreenGuide::wrap(want-pose.yawDegrees);
 // integral term: the motors pull to one side (log6/log7: yaw crept to +8..+15 deg although the left wheel was 15 PWM faster).
 // It learns this steady bias in every phase while the heading error is small (log11: the first sign was seen after 13 cm, so a SEEK-only integral never learned anything and the car walked away from the signs).
 float dts=(float)(now-headAt)*0.001f;headAt=now;if(dts>0.2f)dts=0.2f;
 float ae=err<0?-err:err;
 bool straightPhase=guide.phase==G_PASS||guide.phase==G_SEEK||(guide.phase==G_APPROACH&&guide.passed>=1);   // wanted heading = the straight lane
 if((straightPhase||(guide.phase==G_APPROACH&&gyroVerified))&&ae<12.0f){   // first approach: only once the gyro direction has been confirmed
  float lim=straightPhase?(float)MAX_INTEGRAL_PWM:(float)APPROACH_INTEGRAL_PWM;
  headI+=err*HEADING_I_PWM_PER_DEG_S*dts;if(headI>lim)headI=lim;else if(headI<-lim)headI=-lim;
 }
 int steer=constrain((int)(err*HEADING_PWM_PER_DEG+headI),-MAX_CORRECTION_PWM,MAX_CORRECTION_PWM);
 int speed=(int)(cruise*k);
 outputMotors(speed-steer,speed+steer); // steer > 0 turns left
}

char tx[210];uint16_t txLen=0,txPos=0;
void pumpTx(){
 int ready=Serial.availableForWrite();
 while(txPos<txLen&&ready-->0)Serial.write((uint8_t)tx[txPos++]);
}
void sendTelemetry(uint32_t now){
 if(txPos<txLen)return; // finish previous packet across multiple UART buffer windows
 int n=0;
 if(uint32_t(now-lastStatusAt)>=500){
  lastStatusAt=now;
  n=linkFmt(tx,sizeof(tx),PSTR("{\"N\":221,\"UV\":%u,\"M\":%u,\"PH\":%u,\"F\":%u,\"GY\":%u,\"GS\":%u,\"CA\":%u,\"YW\":%ld,\"D\":%ld,\"L\":%d,\"R\":%d,\"NP\":%u,\"TK\":%u,\"Q\":%u}\n"),
   (unsigned)FIRMWARE_UV,(unsigned)race,(unsigned)guide.phase,(unsigned)errorCode,
   (unsigned)pose.gyro,(unsigned)(pose.gyroSign>0?1:0),(unsigned)pose.calibrating,
   (long)(pose.yawDegrees*10),(long)(pose.dist*10),motorL,motorR,
   (unsigned)guide.passed,(unsigned)guide.kind,(unsigned)logDrops);
 }else if(uint32_t(now-lastSampleAt)>=100){
  lastSampleAt=now;
  bool t=guide.kind!=0;
  n=linkFmt(tx,sizeof(tx),PSTR("{\"N\":230,\"d\":[%lu,%ld,%ld,%ld,%ld,%d,%d,%u,%u,%u,%d,%u,%ld,%ld]}\n"),
   (unsigned long)now,(long)(pose.dist*10),(long)(pose.x*10),(long)(pose.y*10),
   (long)(pose.yawDegrees*10),motorL,motorR,(unsigned)race,(unsigned)guide.phase,
   (unsigned)guide.passed,(int)guide.kind,(unsigned)errorCode,
   (long)(t?guide.tx*10:0),(long)(t?guide.ty*mir*10:0));
 }
 if(n>0&&n<(int)sizeof(tx)){txLen=n;txPos=0;}
 else if(n){logDrops++;txLen=txPos=0;}
}
void setup(){
 Serial.begin(LINK_BAUD);
 pinMode(MOTOR_STBY,OUTPUT);pinMode(MOTOR_LEFT_PWM,OUTPUT);pinMode(MOTOR_RIGHT_PWM,OUTPUT);
 pinMode(MOTOR_LEFT_DIR,OUTPUT);pinMode(MOTOR_RIGHT_DIR,OUTPUT);
 outputMotors(0,0);
 pinMode(KEY_PIN,INPUT_PULLUP); // pressing the chassis button is STOP, never START
 panBegin();panSet(0);
 pose.gyroSign=DRAG_GYRO_SIGN;
 pose.begin(); // keep vehicle still while MPU6050 gyro bias is calibrated
 stoppedMotorsAt=millis();
}
void loop(){
 uint32_t now=millis();
 readCommands();
 static uint32_t lastKey=0;
 if(digitalRead(KEY_PIN)==LOW&&uint32_t(now-lastKey)>250){lastKey=now;if(race!=IDLE)resetRace();}
 bool parked=race!=RUN&&uint32_t(now-stoppedMotorsAt)>1000;
 pose.step(motorL,motorR,now,parked);
 readCommands();
 updateRace(millis());
 pumpTx();sendTelemetry(millis());pumpTx();
}
