// ESP32 firmware on the host: synthetic camera image -> GREEN / RED blob -> N261 packet; Uno packets -> logs.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include "../DragRace_ESP32/DragRace_ESP32.ino"
static int gx0=0,gx1=0,gy0=0,gy1=0,rx0=0,rx1=0,ry0=0,ry1=0;
static void paint(int x,int y,uint8_t *v){
 if(x>=gx0&&x<gx1&&y>=gy0&&y<gy1){v[0]=30;v[1]=190;v[2]=60;}
 if(x>=rx0&&x<rx1&&y>=ry0&&y<ry1){v[0]=200;v[1]=30;v[2]=30;}
}
static void alloc(){
 cellsR=(uint8_t*)malloc(10000);cellsG=(uint8_t*)malloc(10000);componentQueue=(uint16_t*)malloc(20000);
 jpegCache=(uint8_t*)malloc(1000);jpegCap=1000;
 logCap=100;logRows=(LogRow*)malloc(logCap*sizeof(LogRow));cameraCap=50;cameraLog=(CameraSample*)malloc(cameraCap*sizeof(CameraSample));
 static unsigned char fakeJpeg[100];test_fb.buf=fakeJpeg;test_fb.len=100;test_fb_on=true;test_paint=paint;
}
int main(int argc,char**argv){
 alloc();
 if(argc>1&&!strcmp(argv[1],"parse")){ // Uno packets written by uart_contract_test
  std::ifstream f("/tmp/uno_out.txt");std::stringstream ss;ss<<f.rdbuf();
  Serial2.in=ss.str();assert(!Serial2.in.empty());
  while(Serial2.available())uartReceive();
  assert(unoFirmware==63&&unoMode==1);
  assert(unoGyro==1&&unoGS==1);
  assert(logCount>=1);
  const LogRow &r=logRows[logHead];
  assert(r.state==1&&r.phase==1&&r.kind==1&&r.passed==2&&r.sxMm==3000&&r.syMm==-250);
  puts("ESP32 parses Uno N221 / N230 (14 fields) PASS");return 0;
 }
 // 400x296 image: GREEN sign left of the centre, RED sign right
 gx0=60;gx1=100;gy0=100;gy1=140;rx0=280;rx1=340;ry0=90;ry1=150;
 camera_fb_t *fb=esp_camera_fb_get();assert(fb);
 captureAndClassify();
 assert(gBlob.pixels>0&&rBlob.pixels>0);
 assert(gBlob.cx>=190&&gBlob.cx<=210&&gBlob.w>=90&&gBlob.w<=110); // x 60..100 of 400 => centre 200 permille, width 100
 assert(rBlob.cx>=770&&rBlob.cx<=790&&rBlob.w>=140&&rBlob.w<=160);
 char want[80];snprintf(want,sizeof want,"{\"N\":261,\"Q\":%u,\"GP\":%d",(unsigned)camSeq,gBlob.pixels);
 assert(Serial2.out.find(want)!=std::string::npos);
 { std::ofstream o("/tmp/esp_out.txt");o<<Serial2.out; }
 // the same scene at the lowest and at a large resolution: blob geometry (permille) must not change
 test_img_w=160;test_img_h=120;test_fb.width=160;test_fb.height=120;
 gx0=24;gx1=40;gy0=40;gy1=56;rx0=112;rx1=136;ry0=36;ry1=60;
 captureAndClassify();assert(gBlob.pixels>0);assert(gBlob.cx>=190&&gBlob.cx<=210);
 test_img_w=800;test_img_h=600;test_fb.width=800;test_fb.height=600; // decoded at 1/2 scale => 400x300
 gx0=60;gx1=100;gy0=100;gy1=140;rx0=280;rx1=340;ry0=90;ry1=150;
 captureAndClassify();assert(analysisW==400&&gBlob.pixels>0&&gBlob.cx>=190&&gBlob.cx<=210);
 // nothing in view: a valid frame with no blobs is still sent (the Uno needs it to see "nothing")
 gx0=gx1=rx0=rx1=0;Serial2.out.clear();captureAndClassify();
 assert(gBlob.pixels==0&&rBlob.pixels==0&&Serial2.out.find("\"GP\":0")!=std::string::npos&&Serial2.out.find("\"RP\":0")!=std::string::npos);
 puts("ESP32 camera: GREEN / RED blobs at 160x120, 400x296, 800x600 and empty frame PASS");
}
