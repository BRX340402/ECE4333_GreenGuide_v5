#include <cassert>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include "../DragRace_UNO/DragRace_UNO.ino"
static void send(const char *packet){Serial.feed(packet);readCommands();}
static void flush(){int limit=20;while(txPos<txLen&&limit-->0)pumpTx();assert(txPos==txLen);}
int main(){
 test_ms=1000;pose.gyro=true;pose.calibrating=false;pose.biasReady=true;
 // start: out-of-range values are refused, valid ones arm
 send("{\"N\":101,\"S\":30,\"W\":10,\"C\":25,\"M\":150,\"P\":0}\n");assert(race==IDLE);
 send("{\"N\":101,\"S\":65,\"W\":2,\"C\":25,\"M\":150,\"P\":0}\n");assert(race==IDLE);
 send("{\"N\":101,\"S\":65,\"W\":10,\"C\":25,\"M\":150,\"P\":60}\n");assert(race==IDLE);
 send("{\"N\":101,\"S\":65,\"W\":10,\"C\":25,\"M\":150,\"P\":-10}\n");
 assert(race==RUN&&guide.signCm==10&&guide.clearCm==25&&guide.gapCm==150&&drivePan==-10);
 send("{\"N\":101,\"S\":80,\"W\":12,\"C\":30,\"M\":200,\"P\":0}\n");assert(guide.signCm==10); // a start while running is ignored
 // the N261 packet exactly as the ESP32 test printed it
 { std::ifstream f("/tmp/esp_out.txt");std::stringstream ss;ss<<f.rdbuf();assert(!ss.str().empty());
   uint16_t before=lastColorSeq;test_ms=1100;send(ss.str().c_str());assert(lastColorSeq!=before);assert(lastColor==3); }
 // malformed camera packets are dropped
 uint16_t seq=lastColorSeq;
 send("{\"N\":261,\"Q\":900,\"GP\":5,\"GX\":2000,\"GW\":10,\"RP\":0,\"RX\":0,\"RW\":0}\n");assert(lastColorSeq==seq);
 send("{\"N\":261,\"Q\":901,\"GP\":5}\n");assert(lastColorSeq==seq);
 // status and sample packets
 guide.passed=2;guide.kind=1;guide.tx=300.0f;guide.ty=-25.0f;guide.phase=G_APPROACH;
 lastStatusAt=2000;lastSampleAt=0;
 sendTelemetry(2100);assert(txLen>0&&txLen<sizeof(tx));flush();
 std::string sample=Serial.out;Serial.out.clear();
 assert(sample.find("\"N\":230")!=std::string::npos);
 lastStatusAt=0;lastSampleAt=2100;sendTelemetry(2700);assert(txLen>0&&txLen<sizeof(tx));flush();
 std::string status=Serial.out;
 assert(status.find("\"N\":221")!=std::string::npos&&status.find("\"UV\":63")!=std::string::npos);
 assert(status.find("\"GS\":1")!=std::string::npos&&status.find("\"PH\":1")!=std::string::npos&&status.find("\"NP\":2")!=std::string::npos);
 { std::ofstream o("/tmp/uno_out.txt");o<<status<<sample; }
 unsigned long ms;long dm,x,y,yaw,sx,sy;int pl,pr,st,ph,np,tk,fl;
 int parsed=sscanf(sample.c_str(),"{\"N\":230,\"d\":[%lu,%ld,%ld,%ld,%ld,%d,%d,%d,%d,%d,%d,%d,%ld,%ld]",&ms,&dm,&x,&y,&yaw,&pl,&pr,&st,&ph,&np,&tk,&fl,&sx,&sy);
 assert(parsed==14&&st==1&&ph==1&&np==2&&tk==1&&sx==3000&&sy==-250);
 // stop
 send("{\"N\":100}\n");assert(race==IDLE&&motorL==0&&motorR==0);
 // gyro direction and zero / bias commands only while idle
 send("{\"N\":206,\"GS\":0}\n");assert(pose.gyroSign<0);
 send("{\"N\":206,\"GS\":1}\n");assert(pose.gyroSign>0);
 pose.yawDegrees=33;send("{\"N\":213,\"D\":1}\n");assert(pose.yawDegrees==0);
 send("{\"N\":213,\"D\":2}\n");assert(pose.calibrating);
 pose.calibrating=false;
 send("{\"N\":101,\"S\":65,\"W\":10,\"C\":25,\"M\":150,\"P\":0,\"D\":2}\n");assert(race==IDLE);   // side must be 0 or 1
 send("{\"N\":101,\"S\":65,\"W\":10,\"C\":25,\"M\":150,\"P\":0}\n");assert(race==RUN&&mir>0);
 pose.yawDegrees=33;send("{\"N\":213,\"D\":1}\n");assert(pose.yawDegrees==33);   // refused while running
 send("{\"N\":206,\"GS\":0}\n");assert(pose.gyroSign>0);   // refused while running
 send("{\"N\":100}\n");
 puts("UART contract: start limits, N261 from ESP32, STOP, gyro zero / direction, N221 / N230 PASS");
}
