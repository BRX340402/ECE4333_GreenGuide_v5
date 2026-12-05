#include <cassert>
#include <cstdio>
#include "../DragRace_UNO/DragRace_UNO.ino"
static void arm(){pose.gyro=true;pose.calibrating=false;test_ms=1000;armRace(65,10,25,150,0,0);}
int main(){
 arm();assert(race==RUN&&guide.phase==G_SEEK);
 test_ms=1100;updateRace(test_ms);assert(motorL>0&&motorR>0);                     // no sign yet: straight ahead
 // safety stops
 arm();pose.gyro=false;test_ms=1200;updateRace(test_ms);assert(race==FAULT&&errorCode==GYRO_MISSING&&motorL==0&&motorR==0);
 arm();test_ms=1000+CAMERA_STALE_MS+50;updateRace(test_ms);assert(race==FAULT&&errorCode==CAMERA_TIMEOUT&&motorL==0&&motorR==0);
 arm();lastCameraAt=1000+RACE_TIMEOUT_MS;test_ms=1000+RACE_TIMEOUT_MS+10;updateRace(test_ms);assert(race==FAULT&&errorCode==RACE_TIMEOUT);
 // straight run without any sign -> search (stand still, sweep), then FAULT when nothing is found
 arm();pose.x=200;pose.dist=200;lastCameraAt=test_ms;updateRace(test_ms);assert(guide.phase==G_SEARCH&&motorL==0&&motorR==0);
 for(int i=0;i<120&&race==RUN;i++){test_ms+=250;lastCameraAt=test_ms;pose.yawDegrees+=(motorR>motorL)?12.0f:0.0f;updateRace(test_ms);}
 assert(race==FAULT&&errorCode==SEARCH_FAILED&&motorL==0&&motorR==0);
 // a GREEN sign on the left: two frames -> APPROACH, the car steers left towards the point right of the sign
 arm();test_ms=1100;
 acceptCamera(400,150,60,0,0,0,1);test_ms=1250;acceptCamera(400,150,60,0,0,0,2);
 assert(guide.phase==G_APPROACH&&guide.kind==1);
 lastCameraAt=test_ms;updateRace(test_ms);assert(motorR>motorL);                  // turning left
 // the RED sign directly ahead of the car, passed on the right, then stop
 arm();test_ms=1100;
 acceptCamera(0,0,0,300,500,80,3);test_ms=1250;acceptCamera(0,0,0,300,500,80,4);
 assert(guide.phase==G_APPROACH&&guide.kind==2);
 pose.x=guide.tx-5;pose.y=-25;lastCameraAt=test_ms;updateRace(test_ms);assert(guide.phase==G_PASS);
 pose.x=guide.tx+PASS_MARGIN_CM+5;lastCameraAt=test_ms;updateRace(test_ms);
 assert(race==FINISHED&&errorCode==OK&&motorL==0&&motorR==0&&guide.phase==G_DONE);
 // signs on the RIGHT: the same picture mirrored turns the car right, and its steering carries the right-side trim
 pose.gyro=true;pose.calibrating=false;test_ms=5000;armRace(65,10,25,150,0,1);test_ms=5400;   // the camera image is ignored while the pan servo is still moving
 acceptCamera(400,850,60,0,0,0,11);test_ms=5550;acceptCamera(400,850,60,0,0,0,12);
 assert(guide.phase==G_APPROACH&&guide.kind==1&&mir<0);
 lastCameraAt=test_ms;updateRace(test_ms);assert(motorL>motorR);                  // turning right
 assert(drivePan==(int8_t)(-SIDE_TUNE[1].panAdd));                                 // extra pan towards the right-hand signs
 puts("UNO controller: straight seek, approach, red pass + stop, search fault, safety stops PASS");
}
