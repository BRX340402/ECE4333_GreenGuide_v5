#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include "esp_camera.h"
#include <esp_heap_caps.h>
#define CAMERA_MODEL_M5STACK_WIDE
#include "camera_pins.h" // exact ESP32-WROVER camera pin mapping from Test23
#include "RoiCamera.h"   // Test23 RGB classifiers, GREEN / RED blobs

// Dedicated lightweight ESP32 firmware (v5): GREEN sign row, last sign RED. No Edge Impulse, no FOMO, no STOP sign.
// The ESP32 only reports where the GREEN / RED blobs are in the image; the Uno plans the path (GreenGuide.h).
static const char *WIFI_NAME="ECE4333_GREENRED";
static const char *WIFI_PASS="12345678";
static const int UART_RX=33,UART_TX=4; // must match team's ESP32 wiring
static const uint32_t LINK_BAUD=19200;
static const uint32_t CAPTURE_INTERVAL_MS=100;
static const uint16_t EXPECT_UNO_UV=63;
WebServer web(80);      // control page and JSON, served from loop()
WebServer preview(81);  // camera preview JPEG only, served from its own task so a slow phone never blocks the control page
SemaphoreHandle_t frameMutex=nullptr,cameraMutex=nullptr,uartMutex=nullptr;
volatile bool resolutionBusy=false;
Preferences prefs;
uint8_t *cellsR=nullptr,*cellsG=nullptr;
uint16_t *componentQueue=nullptr;
uint8_t *jpegCache=nullptr;
size_t jpegCap=0,jpegLen=0;
uint32_t lastCameraAt=0,captureErrors=0,frameCount=0,lastUnoAt=0;
uint16_t camSeq=0;
BlobOut gBlob={0,0,0,0,0},rBlob={0,0,0,0,0};
int analysisW=0,analysisH=0;
bool cameraReady=false;
bool apReady=false, allocationReady=false, visionInitAttempted=false;
const char *bootIssue="initializing camera";
int unoMode=-1,unoGyro=0,unoFirmware=0,unoGS=-1;
uint8_t gyroSignPref=1; // gyro sign +1 (1) or -1 (0). Saved on the ESP32 and re-sent to the Uno after every Uno reset.
String unoStatus="{}";

// Camera resolutions offered on the web page (analysis is always scaled to at most 400x400).
struct Res{const char *name;framesize_t fs;int w,h;};
static const Res RES[]={{"qqvga",FRAMESIZE_QQVGA,160,120},{"qvga",FRAMESIZE_QVGA,320,240},{"cif",FRAMESIZE_CIF,400,296},
                        {"vga",FRAMESIZE_VGA,640,480},{"svga",FRAMESIZE_SVGA,800,600}};
static const int RES_COUNT=sizeof(RES)/sizeof(RES[0]);
int resIndex=2; // CIF at start

// Store telemetry records in PSRAM, not in the Arduino Uno's 2 kB SRAM.
struct LogRow {
 uint32_t ms;
 int32_t distMm,xMm,yMm,yaw10,sxMm,syMm;
 int16_t pwmL,pwmR;
 int8_t state,phase,passed,kind,fault;
};
LogRow *logRows=nullptr;
size_t logCap=0,logCount=0,logHead=0;
unsigned long totalRecords=0,logLost=0;
struct CameraSample {uint32_t ms;uint16_t seq;int16_t gp,rp,gx,gw,rx,rw,gt,gh,rt,rh;};
CameraSample *cameraLog=nullptr;size_t cameraCap=0,cameraHead=0,cameraCount=0;
void cameraRecord(){
 if(!cameraLog||!cameraCap)return;
 if(cameraCount==cameraCap){cameraHead=(cameraHead+1)%cameraCap;cameraCount--;}
 CameraSample &s=cameraLog[(cameraHead+cameraCount)%cameraCap];cameraCount++;
 s.ms=lastCameraAt;s.seq=camSeq;s.gp=gBlob.pixels;s.rp=rBlob.pixels;s.gx=gBlob.cx;s.gw=gBlob.w;s.rx=rBlob.cx;s.rw=rBlob.w;s.gt=gBlob.top;s.gh=gBlob.h;s.rt=rBlob.top;s.rh=rBlob.h;
}
void addLog(const LogRow &r){
 if(!logRows)return;
 if(logCount==logCap){logHead=(logHead+1)%logCap;logCount--;logLost++;}
 logRows[(logHead+logCount)%logCap]=r;logCount++;totalRecords++;
}
void clearLog(){logHead=logCount=0;totalRecords=logLost=0;cameraHead=cameraCount=0;}

// UART framing: parse only the two packet types sent by DragRace_UNO (N221 status, N230 sample).
static int fieldOf(const char *s,const char *key,int fallback){
 const char *p=strstr(s,key);return p?atoi(p+strlen(key)):fallback;
}
// Every packet to the Uno goes through here: web handlers and the camera task both write, lines must not interleave.
static void sendUno(const char *fmt,...){
 char b[160];va_list ap;va_start(ap,fmt);int n=vsnprintf(b,sizeof b,fmt,ap);va_end(ap);
 if(n<=0||n>=(int)sizeof b)return;
 if(uartMutex)xSemaphoreTake(uartMutex,portMAX_DELAY);
 Serial2.write((const uint8_t*)b,(size_t)n);
 if(uartMutex)xSemaphoreGive(uartMutex);
}
char uart[200];uint16_t uartLen=0;bool reading=false;
void uartReceive(){
 int budget=180;
 while(budget--&&Serial2.available()){
  char ch=(char)Serial2.read();
  if(ch=='{'){reading=true;uartLen=0;}
  if(!reading)continue;
  if(uartLen>=sizeof(uart)-1){reading=false;continue;}
  uart[uartLen++]=ch;
  if(ch!='}')continue;
  uart[uartLen]=0;reading=false;
  if(strncmp(uart,"{\"N\":221,",9)==0){
   int uv,m;
   if(sscanf(uart,"{\"N\":221,\"UV\":%d,\"M\":%d",&uv,&m)==2){
    unoMode=m;unoFirmware=uv;lastUnoAt=millis();
    unoGyro=fieldOf(uart,"\"GY\":",0);unoGS=fieldOf(uart,"\"GS\":",-1);
    unoStatus=uart;
   }
  }else if(strncmp(uart,"{\"N\":230,",9)==0){
   unsigned long ms;long dist,x,y,yaw,sx,sy;
   int pl,pr,state,phase,passed,kind,fault;
   if(sscanf(uart,"{\"N\":230,\"d\":[%lu,%ld,%ld,%ld,%ld,%d,%d,%d,%d,%d,%d,%d,%ld,%ld]",
     &ms,&dist,&x,&y,&yaw,&pl,&pr,&state,&phase,&passed,&kind,&fault,&sx,&sy)==14){
    LogRow row={};row.ms=ms;row.distMm=dist;row.xMm=x;row.yMm=y;row.yaw10=yaw;row.sxMm=sx;row.syMm=sy;
    row.pwmL=pl;row.pwmR=pr;row.state=state;row.phase=phase;row.passed=passed;row.kind=kind;row.fault=fault;
    addLog(row);
   }
  }
 }
}

bool cameraStart(){
 camera_config_t c={};c.ledc_channel=LEDC_CHANNEL_0;c.ledc_timer=LEDC_TIMER_0;
 c.pin_d0=Y2_GPIO_NUM;c.pin_d1=Y3_GPIO_NUM;c.pin_d2=Y4_GPIO_NUM;c.pin_d3=Y5_GPIO_NUM;
 c.pin_d4=Y6_GPIO_NUM;c.pin_d5=Y7_GPIO_NUM;c.pin_d6=Y8_GPIO_NUM;c.pin_d7=Y9_GPIO_NUM;
 c.pin_xclk=XCLK_GPIO_NUM;c.pin_pclk=PCLK_GPIO_NUM;c.pin_vsync=VSYNC_GPIO_NUM;c.pin_href=HREF_GPIO_NUM;
 c.pin_sscb_sda=SIOD_GPIO_NUM;c.pin_sscb_scl=SIOC_GPIO_NUM;
 c.pin_pwdn=PWDN_GPIO_NUM;c.pin_reset=RESET_GPIO_NUM;
 c.xclk_freq_hz=10000000;c.pixel_format=PIXFORMAT_JPEG;
 // The frame buffer is sized from the INITIAL frame size: start at SVGA (PSRAM boards) so the resolutions
 // offered on the web page all fit, then drop to CIF. Boards without PSRAM stay at CIF.
 c.frame_size=psramFound()?FRAMESIZE_SVGA:FRAMESIZE_CIF;c.jpeg_quality=12;c.fb_count=1;
 if(esp_camera_init(&c)!=ESP_OK)return false;
 sensor_t *s=esp_camera_sensor_get();
 if(!s||s->set_framesize(s,FRAMESIZE_CIF)!=0)return false;
 resIndex=2;
 s->set_vflip(s,0);s->set_hmirror(s,0);
 return true;
}
String applyResolution(int idx);
// Returns "" on success, otherwise the reason. The old resolution is restored when no valid frame arrives.
String setResolution(const String &name){
 int idx=-1;for(int i=0;i<RES_COUNT;i++)if(name==RES[i].name)idx=i;
 if(idx<0)return "Unknown resolution";
 if(!cameraReady)return "Camera not ready";
 if(!psramFound()&&RES[idx].w>400)return "This board has no PSRAM: 400x296 is the largest size";
 if(resolutionBusy)return "A resolution change is already running";
 if(cameraMutex&&xSemaphoreTake(cameraMutex,pdMS_TO_TICKS(3000))!=pdTRUE)return "Camera busy, try again";
 resolutionBusy=true;
 String result=applyResolution(idx);
 resolutionBusy=false;
 if(cameraMutex)xSemaphoreGive(cameraMutex);
 return result;
}
String applyResolution(int idx){
 sensor_t *s=esp_camera_sensor_get();if(!s)return "Camera not ready";
 framesize_t old=s->status.framesize;
 if(s->set_framesize(s,RES[idx].fs)!=0)return "The camera rejected that resolution";
 delay(200);
 bool ok=false;
 for(int i=0;i<6&&!ok;i++){
  camera_fb_t *fb=esp_camera_fb_get();
  if(fb){ok=fb->width==RES[idx].w&&fb->height==RES[idx].h;esp_camera_fb_return(fb);}
  delay(40);
 }
 if(!ok){s->set_framesize(s,old);delay(100);return "No valid frame at that resolution; the previous resolution was restored";}
 resIndex=idx;jpegLen=0;gBlob=BlobOut{0,0,0,0,0};rBlob=gBlob;frameCount=0;
 return "";
}
void captureAndClassify(){
 camera_fb_t *fb=esp_camera_fb_get();
 if(!fb){captureErrors++;return;}
 RedRegion r[2];bool valid=scanRaceROI(fb,cellsR,cellsG,componentQueue,r);
 if(valid){
  analysisW=r[0].imageW;analysisH=r[0].imageH;
  const int minPx=minBlobPixels(analysisW,analysisH);
  rBlob=blobOut(r[0].pixels,r[0].x,r[0].y,r[0].w,r[0].h,analysisW,analysisH,minPx);
  gBlob=blobOut(r[1].pixels,r[1].x,r[1].y,r[1].w,r[1].h,analysisW,analysisH,minPx);
  lastCameraAt=millis();frameCount++;
  sendUno("{\"N\":261,\"Q\":%u,\"GP\":%d,\"GX\":%d,\"GW\":%d,\"RP\":%d,\"RX\":%d,\"RW\":%d}\n",
   (unsigned)++camSeq,gBlob.pixels,gBlob.cx,gBlob.w,rBlob.pixels,rBlob.cx,rBlob.w);
  cameraRecord();
  // Keep a JPEG copy for the browser. No extra camera capture or 2nd decoder.
  // If the preview task is still sending the previous picture, skip this copy instead of waiting.
  if(fb->len<=jpegCap&&(!frameMutex||xSemaphoreTake(frameMutex,0)==pdTRUE)){
   memcpy(jpegCache,fb->buf,fb->len);jpegLen=fb->len;
   if(frameMutex)xSemaphoreGive(frameMutex);
  }
 }else captureErrors++;
 esp_camera_fb_return(fb);
}
const char PAGE[] PROGMEM=R"DRAGPAGE(
<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ECE 4333 Green Sign Row / Red Finish</title>
<style>body{font-family:system-ui,Arial;background:#f6f8fc;color:#182435;margin:0 auto;padding:16px;max-width:900px}
section{background:white;padding:15px 18px;margin:14px 0;border:1px solid #dbe2ee;border-radius:12px}
button,input,select{font:inherit}button{padding:10px 15px;margin:5px;border-radius:7px;cursor:pointer}
button.go{background:#1765c1;border:0;color:white}button.stop{background:#bd2f36;border:0;color:white}
input[type=number]{width:80px;padding:5px}label{display:inline-block;margin:4px 14px 4px 0}
#preview{position:relative;max-width:640px;overflow:hidden;background:#222}
#preview img{width:100%;display:block}.box{position:absolute;box-sizing:border-box;display:none}
.roi{border:2px dashed #00a9ed;left:0;top:15%;width:100%;height:75%;display:block}
.chip{display:inline-block;padding:6px 12px;margin:3px 8px 3px 0;border-radius:16px;font-weight:600;background:#e5eaf0;color:#556}
.chip.g{background:#12a453;color:white}.chip.r{background:#c52222;color:white}
code,pre{white-space:pre-wrap;overflow-wrap:anywhere}a{color:#1765c1}small{color:#4a5a70}
</style></head><body><h2>ECE 4333 &mdash; Green Sign Row / Red Finish</h2>
<p>The car keeps the GREEN signs on its LEFT (or RIGHT, see the setting below), passes each one on the opposite side along a straight line, then looks for the next one. After it has passed the RED sign it stops.</p>
<section><h3>Control</h3>
<label>Speed (PWM 45&ndash;105): <input id="speed" type="number" min="45" max="105" value="80"></label>
<label>Sign width (cm): <input id="sign" type="number" min="3" max="40" value="10"></label>
<label>Side clearance (cm): <input id="clear" type="number" min="5" max="60" value="25"></label>
<label>Max straight run without a sign (cm): <input id="gap" type="number" min="40" max="400" value="150"></label>
<label>Camera pan while driving (&deg;, + = towards the signs): <input id="pan" type="number" min="-30" max="45" value="0"></label>
<label>Signs stand on the car's: <select id="side"><option value="0" selected>LEFT (default)</option><option value="1">RIGHT</option></select></label>
<p><button class="go" onclick="cmd('start')">START</button><button class="stop" onclick="cmd('stop')">STOP CAR</button></p>
<p id="feedback">Ready. Test with the drive wheels raised first.</p>
<p><small>Sign width scales every distance estimate: if the car reaches a sign too early or too late, correct this value. START begins immediately: the car drives straight until it sees the first sign. It never starts by itself.</small></p>
</section>
<section><h3>Camera detection (live)</h3>
<div><span class="chip" id="gchip">GREEN: not detected</span><span class="chip" id="rchip">RED: not detected</span></div>
<div id="preview"><img id="shot" alt="Camera preview"><div class="box roi"></div><div class="box" id="gbox" style="border:3px solid #12ff7a"></div><div class="box" id="rbox" style="border:3px solid #ff3030"></div></div>
<p id="colors">Waiting for camera...</p>
<p><label>Resolution: <select id="res"><option value="qqvga">160 x 120</option><option value="qvga">320 x 240</option><option value="cif" selected>400 x 296 (CIF)</option><option value="vga">640 x 480</option><option value="svga">800 x 600</option></select></label>
<button onclick="setRes()">Apply resolution</button> <span id="resmsg"></span></p>
<p><small>The dashed rectangle is the detection window. Coloured boxes show the blobs sent to the Uno. Higher resolutions are scaled down to at most 400 x 400 for analysis. Change the resolution only while the car is stopped.</small></p></section>
<section><h3>Gyro</h3>
<p id="gyrotxt">Yaw: ...</p>
<label>Gyro sign: <select id="gsign" onchange="setSign()"><option value="1">Normal (+1)</option><option value="0">Inverted (-1)</option></select></label>
<button onclick="gyro(1)">Zero heading and position</button><button onclick="gyro(2)">Re-measure gyro bias (keep the car still, 1 s)</button>
<p><small>Test it every time you change anything: stop the car, turn it by hand to the LEFT and watch Yaw. It must become POSITIVE; if it becomes negative, switch the sign. A wrong sign makes the car curve and spin (the Uno stops with GYRO DIRECTION INVERTED). The choice is kept on the ESP32 and re-sent to the Uno after a reset. Zeroing works only while the car is idle.</small></p></section>
<section><h3>Race telemetry</h3><pre id="status">Waiting for Arduino UNO UV=63...</pre>
<p><a href="/log.csv">Download samples CSV</a> &middot; <a href="/camera.csv">Camera detection CSV</a> &middot; <a href="/map.svg" target="_blank">Estimated path and signs (SVG)</a>
 &middot; <button onclick="cmd('clear')">Clear log (stopped only)</button></p>
<p><small>Positions come from motor PWM and the gyroscope (no wheel encoders) and the sign positions from the camera, so they are estimates, not a survey.</small></p></section>
<script>
const $=id=>document.getElementById(id);
const states=['IDLE','RUNNING','FINISHED (RED sign passed)','FAULT'];
const phases=['SEEK: driving straight, looking for a sign','APPROACH: heading for the free side of a sign','PASS: straight past the sign','SEARCH: camera sweep / slow turn','DONE'];
const faults=['none','CAMERA STALE','GYRO LOST','RACE TIMEOUT','OPERATOR STOP','NO SIGN FOUND (search failed)','GYRO DIRECTION INVERTED (switch the gyro sign)'];
const kinds=['none','GREEN','RED'];
const FOCAL=866;
function num(id){return encodeURIComponent($(id).value);}
async function post(url){
 const c=new AbortController(),timer=setTimeout(()=>c.abort(),6000);
 try{const r=await fetch(url,{method:'POST',cache:'no-store',signal:c.signal});const t=await r.text();return {ok:r.ok,text:t};}
 catch(e){return {ok:false,text:(e.name==='AbortError'?'No answer within 6 s':'Network error')+' ('+e.message+'). Check the Wi-Fi link to the car and press again.'};}
 finally{clearTimeout(timer);}
}
async function cmd(action){
 const url=action==='start'?'/start?speed='+num('speed')+'&sign='+num('sign')+'&clear='+num('clear')+'&gap='+num('gap')+'&pan='+num('pan')+'&side='+$('side').value:action==='stop'?'/stop':'/clear';
 const r=await post(url);$('feedback').textContent=(r.ok?'OK: ':'Blocked: ')+r.text;
}
async function gyro(v){const r=await post('/gyro?value='+v);$('feedback').textContent=(r.ok?'OK: ':'Blocked: ')+r.text;}
async function setSign(){const r=await post('/gyrosign?value='+$('gsign').value);$('feedback').textContent=(r.ok?'OK: ':'Blocked: ')+r.text;}
async function setRes(){$('resmsg').textContent='Switching...';const r=await post('/framesize?value='+$('res').value);$('resmsg').textContent=(r.ok?'OK: ':'Failed: ')+r.text;}
function place(el,cx,w,top,h){
 if(!w){el.style.display='none';return;}
 el.style.display='block';el.style.left=((cx-w/2)/10)+'%';el.style.width=(w/10)+'%';el.style.top=(top/10)+'%';el.style.height=(h/10)+'%';
}
function describe(name,px,cx,w){
 if(!px)return name+': not detected';
 const bearing=Math.atan((cx-500)/FOCAL)*57.3,dist=$('sign').value*FOCAL/Math.max(w,1);
 return name+': detected, '+Math.abs(bearing).toFixed(0)+'° '+(bearing<0?'left':'right')+', about '+dist.toFixed(0)+' cm';
}
let gsInit=false;
let failures=0;
async function status(){
 const c=new AbortController(),timer=setTimeout(()=>c.abort(),3000);
 try{const r=await fetch('/status',{cache:'no-store',signal:c.signal}),d=await r.json(),u=d.uno||{};failures=0;
 $('gchip').textContent=describe('GREEN',d.gp,d.gx,d.gw);$('gchip').className='chip'+(d.gp?' g':'');
 $('rchip').textContent=describe('RED',d.rp,d.rx,d.rw);$('rchip').className='chip'+(d.rp?' r':'');
 place($('gbox'),d.gx,d.gw,d.gt,d.gh);place($('rbox'),d.rx,d.rw,d.rt,d.rh);
 $('colors').textContent='Pixels: GREEN='+d.gp+' RED='+d.rp+' | analysis '+d.aw+'x'+d.ah+' | camera '+d.res+' | '+d.frames+' valid frames';
 if(!gsInit&&u.GS!==undefined){$('gsign').value=String(d.gs_pref);gsInit=true;}
 $('gyrotxt').textContent='Yaw: '+((u.YW||0)/10).toFixed(1)+'° | gyro working: '+(u.GY?'yes':'NO')+(u.CA?' | re-measuring bias...':'')+' | sign in Uno: '+(u.GS?'+1':'-1');
 $('status').textContent='UNO '+(u.UV||'?')+' | '+(states[u.M]||'Not connected')+
 '\nPhase: '+(phases[u.PH]||'?')+' | target: '+(kinds[u.TK]||'?')+' | signs passed: '+(u.NP||0)+
 '\nEstimated distance: '+((u.D||0)/10).toFixed(1)+' cm | wheel PWM L/R: '+(u.L||0)+' / '+(u.R||0)+
 '\nFault: '+(faults[u.F]||'?')+' | log rows: '+d.rows+' lost: '+d.log_lost+
 '\nCamera age: '+d.cam_age_ms+' ms | Uno age: '+d.uno_age_ms+' ms'+
 '\nAP active: '+d.ap_ready+' | Camera ready: '+d.camera_ready+' | Startup: '+d.startup_issue;
 }catch(e){if(++failures>=3)$('status').textContent='No answer from the car for '+failures+' polls ('+e.message+'). The last values are no longer current. Check the Wi-Fi link and the car power.';}
 finally{clearTimeout(timer);setTimeout(status,500);} // next poll only after this one finished: requests never pile up
}
status();
// The preview comes from its own server on port 81; the next picture is requested only after the last one loaded.
function nextFrame(){const img=$('shot');img.onload=img.onerror=()=>setTimeout(nextFrame,600);img.src='http://'+location.hostname+':81/frame?t='+Date.now();}
nextFrame();
</script></body></html>
)DRAGPAGE";

void sendPage(){web.sendHeader("Cache-Control","no-store");web.send_P(200,"text/html; charset=utf-8",PAGE);}
// Preview server (port 81, own task): the JPEG is sent in small pieces while holding frameMutex.
void sendFrame(){
 if(!jpegLen){preview.send(503,"text/plain","No camera frame");return;}
 if(frameMutex&&xSemaphoreTake(frameMutex,pdMS_TO_TICKS(300))!=pdTRUE){preview.send(503,"text/plain","Frame busy");return;}
 size_t len=jpegLen,sent=0;int stalls=0;
 preview.sendHeader("Cache-Control","no-store");
 preview.sendHeader("Access-Control-Allow-Origin","*");
 preview.setContentLength(len);preview.send(200,"image/jpeg","");
 auto client=preview.client();
 while(sent<len&&stalls<100){
  size_t n=len-sent<1400?len-sent:1400;
  size_t w=client.write(jpegCache+sent,n);
  if(w==0){stalls++;vTaskDelay(pdMS_TO_TICKS(5));}else{stalls=0;sent+=w;}
  vTaskDelay(1);
 }
 if(frameMutex)xSemaphoreGive(frameMutex);
}
void sendStatus(){
 String s="{\"cam_age_ms\":"+String(lastCameraAt?millis()-lastCameraAt:999999UL)+",\"uno_age_ms\":"+String(lastUnoAt?millis()-lastUnoAt:999999UL);
 s+=",\"gp\":"+String(gBlob.pixels)+",\"gx\":"+String(gBlob.cx)+",\"gw\":"+String(gBlob.w)+",\"gt\":"+String(gBlob.top)+",\"gh\":"+String(gBlob.h);
 s+=",\"rp\":"+String(rBlob.pixels)+",\"rx\":"+String(rBlob.cx)+",\"rw\":"+String(rBlob.w)+",\"rt\":"+String(rBlob.top)+",\"rh\":"+String(rBlob.h);
 s+=",\"aw\":"+String(analysisW)+",\"ah\":"+String(analysisH)+",\"res\":\""+String(RES[resIndex].name)+"\",\"gs_pref\":"+String((int)gyroSignPref);
 s+=",\"frames\":"+String(frameCount)+",\"rows\":"+String(logCount);
 s+=",\"log_lost\":"+String(logLost)+",\"camera_errors\":"+String(captureErrors);
 s+=",\"ap_ready\":"+String(apReady?1:0)+",\"camera_ready\":"+String(cameraReady?1:0);
 s+=",\"startup_issue\":\""+String(bootIssue)+"\",\"uno\":"+unoStatus+"}";
 web.sendHeader("Cache-Control","no-store");web.send(200,"application/json",s);
}
static bool unoIdleAndFresh(){return unoMode==0&&unoFirmware==EXPECT_UNO_UV&&uint32_t(millis()-lastUnoAt)<1200;}
void startRace(){
 if(!unoIdleAndFresh()||unoGyro!=1){
  web.send(409,"text/plain","Matching Uno firmware UV=63 must be IDLE with a working gyro. Check the status.");return;
 }
 if(!cameraReady||frameCount<2||uint32_t(millis()-lastCameraAt)>600){
  web.send(409,"text/plain","Camera frames are missing or stale.");return;
 }
 int speed=web.arg("speed").toInt(),sign=web.arg("sign").toInt(),clear=web.arg("clear").toInt(),gap=web.arg("gap").toInt(),pan=web.arg("pan").toInt(),side=web.arg("side").toInt();
 if(speed<45||speed>105||sign<3||sign>40||clear<5||clear>60||gap<40||gap>400||pan<-30||pan>45||side<0||side>1){
  web.send(400,"text/plain","Use speed 45..105, sign width 3..40 cm, clearance 5..60 cm, max run 40..400 cm, pan -30..45.");return;
 }
 clearLog();
 sendUno("{\"N\":101,\"S\":%d,\"W\":%d,\"C\":%d,\"M\":%d,\"P\":%d,\"D\":%d}\n",speed,sign,clear,gap,pan,side);
 web.send(200,"text/plain","START sent: driving straight until the first sign is seen.");
}
void stopRace(){sendUno("{\"N\":100}\n");web.send(200,"text/plain","STOP sent; verify motors are off.");}
void clearRaceLog(){
 if(unoMode!=0 || uint32_t(millis()-lastUnoAt)>1200){web.send(409,"text/plain","Stop and wait for IDLE before clearing logs.");return;}
 clearLog();web.send(200,"text/plain","Log cleared.");
}
void gyroAction(){
 int v=web.arg("value").toInt();
 if(!unoIdleAndFresh()){web.send(409,"text/plain","Uno must be connected and IDLE (stop the car first).");return;}
 if(v!=1&&v!=2){web.send(400,"text/plain","Use 1 (zero) or 2 (re-measure bias).");return;}
 sendUno("{\"N\":213,\"D\":%d}\n",v);
 web.send(200,"text/plain",v==1?"Heading and position zeroed.":"Re-measuring the gyro bias for 1 s: keep the car still.");
}
void gyroSign(){
 int v=web.arg("value").toInt();
 if(v!=0&&v!=1){web.send(400,"text/plain","Use 0 or 1.");return;}
 gyroSignPref=(uint8_t)v;prefs.putUChar("gs",gyroSignPref);
 if(unoIdleAndFresh())sendUno("{\"N\":206,\"GS\":%d}\n",v);
 web.send(200,"text/plain",v?"Gyro sign +1 saved. Check: turn the car left by hand, Yaw must rise.":"Gyro sign -1 saved. Check: turn the car left by hand, Yaw must rise.");
}
void framesizeAction(){
 if(unoMode==1){web.send(409,"text/plain","Stop the car before changing the resolution.");return;}
 String err=setResolution(web.arg("value"));
 if(err.length()==0)web.send(200,"text/plain",String("Camera now ")+RES[resIndex].name+" ("+String(RES[resIndex].w)+"x"+String(RES[resIndex].h)+").");
 else web.send(409,"text/plain",err);
}
void csvLog(){
 if(unoMode==1){web.send(409,"text/plain","Stop the race before downloading logs.");return;}
 web.sendHeader("Cache-Control","no-store");
 web.setContentLength(CONTENT_LENGTH_UNKNOWN);web.send(200,"text/csv","");
 web.sendContent("t_ms,x_cm,y_cm,yaw_deg,distance_cm,pwm_l,pwm_r,state,phase,signs_passed,target_kind,target_x_cm,target_y_cm,fault\n");
 for(size_t i=0;i<logCount;i++){
  const LogRow &r=logRows[(logHead+i)%logCap];
  char b[180];
  snprintf(b,sizeof(b),"%lu,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%.1f,%.1f,%d\n",
   (unsigned long)r.ms,r.xMm/10.0f,r.yMm/10.0f,r.yaw10/10.0f,r.distMm/10.0f,
   r.pwmL,r.pwmR,r.state,r.phase,r.passed,r.kind,r.sxMm/10.0f,r.syMm/10.0f,r.fault);
  web.sendContent(b);
  if(i%24==0)delay(1);
 }
 web.sendContent("");
}
void cameraCsv(){
 if(unoMode==1){web.send(409,"text/plain","Stop before downloading camera logs.");return;}
 web.setContentLength(CONTENT_LENGTH_UNKNOWN);web.send(200,"text/csv","");
 web.sendContent("esp_ms,frame_seq,green_pixels,green_cx_pm,green_w_pm,red_pixels,red_cx_pm,red_w_pm,green_top_pm,green_h_pm,red_top_pm,red_h_pm\n");
 for(size_t i=0;i<cameraCount;i++){
  const CameraSample &r=cameraLog[(cameraHead+i)%cameraCap];char b[150];
  snprintf(b,sizeof(b),"%lu,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",(unsigned long)r.ms,(unsigned)r.seq,r.gp,r.gx,r.gw,r.rp,r.rx,r.rw,r.gt,r.gh,r.rt,r.rh);
  web.sendContent(b);
 }
 web.sendContent("");
}
// Path and signs, scaled to fit: x ahead (right on the page), y to the left (up on the page).
void svgMap(){
 if(unoMode==1){web.send(409,"text/plain","Stop the race before rendering the map.");return;}
 float minX=0,maxX=100,minY=-30,maxY=30;
 for(size_t i=0;i<logCount;i++){
  const LogRow &r=logRows[(logHead+i)%logCap];
  float x=r.xMm/10.0f,y=r.yMm/10.0f;
  if(x<minX)minX=x;if(x>maxX)maxX=x;if(y<minY)minY=y;if(y>maxY)maxY=y;
  if(r.kind){float sx=r.sxMm/10.0f,sy=r.syMm/10.0f;if(sx<minX)minX=sx;if(sx>maxX)maxX=sx;if(sy<minY)minY=sy;if(sy>maxY)maxY=sy;}
 }
 float scale=800.0f/(maxX-minX);float sy2=280.0f/(maxY-minY);if(sy2<scale)scale=sy2;
 web.setContentLength(CONTENT_LENGTH_UNKNOWN);web.send(200,"image/svg+xml","");
 web.sendContent("<svg xmlns='http://www.w3.org/2000/svg' width='900' height='350' viewBox='0 0 900 350'><rect width='900' height='350' fill='#fafcff'/><text x='30' y='24' font-family='Arial' font-size='16'>Estimated path (blue) and signs: green = passed GREEN sign, red = final RED sign</text>");
 char part[200];
 int px0=50,py0=325;bool first=true;int prevPassed=0;int lastKind=0;float lastSx=0,lastSy=0;int ppx=0,ppy=0;
 for(size_t i=0;i<logCount;i++){
  const LogRow &r=logRows[(logHead+i)%logCap];
  int px=px0+(int)((r.xMm/10.0f-minX)*scale),py=py0-(int)((r.yMm/10.0f-minY)*scale);
  if(!first){snprintf(part,sizeof(part),"<line x1='%d' y1='%d' x2='%d' y2='%d' stroke='#087bc1' stroke-width='2'/>",ppx,ppy,px,py);web.sendContent(part);}
  if(r.passed>prevPassed&&lastKind==1){ // a GREEN sign was just passed: draw it where the car estimated it
   snprintf(part,sizeof(part),"<circle cx='%d' cy='%d' r='6' fill='#12a453'/>",px0+(int)((lastSx-minX)*scale),py0-(int)((lastSy-minY)*scale));web.sendContent(part);
  }
  if(r.state==2&&lastKind==2){
   snprintf(part,sizeof(part),"<circle cx='%d' cy='%d' r='8' fill='#c52222'/><text x='%d' y='%d' font-size='12' font-family='Arial'>red sign passed, stop</text>",px0+(int)((lastSx-minX)*scale),py0-(int)((lastSy-minY)*scale),px0+(int)((lastSx-minX)*scale)+10,py0-(int)((lastSy-minY)*scale)-10);web.sendContent(part);
  }
  prevPassed=r.passed;if(r.kind){lastKind=r.kind;lastSx=r.sxMm/10.0f;lastSy=r.syMm/10.0f;}
  ppx=px;ppy=py;first=false;
  if(i%50==0)delay(1);
 }
 web.sendContent("<text x='28' y='345' font-family='Arial' font-size='12'>Estimates from PWM, gyro and camera size; compare with the real track.</text></svg>");
 web.sendContent("");
}
void health(){
 String s="Green sign row / red finish | AP="+String(apReady?"OK":"FAILED")+
 " | Camera="+String(cameraReady?"READY":"NOT READY")+
 " | Startup="+String(bootIssue)+
 " | Uno="+String(unoFirmware)+
 " | Open /status for full JSON";
 web.send(200,"text/plain",s);
}
void initVisionAndLogging(){
 // Initialize *after* Wi-Fi has already started so boot faults remain diagnosable.
 if(psramFound()){
  cellsR=(uint8_t*)ps_malloc(10000);cellsG=(uint8_t*)ps_malloc(10000);
  componentQueue=(uint16_t*)ps_malloc(20000);
  jpegCache=(uint8_t*)ps_malloc(120000);jpegCap=120000;
  logCap=2200;logRows=(LogRow*)ps_malloc(logCap*sizeof(LogRow));
  cameraCap=1800;cameraLog=(CameraSample*)ps_malloc(cameraCap*sizeof(CameraSample));
 }else{
  cellsR=(uint8_t*)malloc(10000);cellsG=(uint8_t*)malloc(10000);
  componentQueue=(uint16_t*)malloc(20000);
  jpegCache=(uint8_t*)malloc(45000);jpegCap=45000;
  logCap=150;logRows=(LogRow*)malloc(logCap*sizeof(LogRow));
  cameraCap=120;cameraLog=(CameraSample*)malloc(cameraCap*sizeof(CameraSample));
 }
 if(!cellsR||!cellsG||!componentQueue||!jpegCache||!logRows||!cameraLog){
  bootIssue="camera/log buffers allocation failed - motors disabled";
  Serial.println("ERROR: memory allocation. Web diagnostics remain accessible; do not drive.");
  return;
 }
 allocationReady=true;
 cameraReady=cameraStart();
 bootIssue=cameraReady?"OK":"ESP32 camera initialization failed - check board, pins and power";
 Serial.printf("Camera: %d; startup issue: %s\n",(int)cameraReady,bootIssue);
}
void captureTask(void*){
 for(;;){
  if(!resolutionBusy&&xSemaphoreTake(cameraMutex,pdMS_TO_TICKS(50))==pdTRUE){
   captureAndClassify();
   xSemaphoreGive(cameraMutex);
  }
  vTaskDelay(pdMS_TO_TICKS(CAPTURE_INTERVAL_MS));
 }
}
void previewTask(void*){for(;;){preview.handleClient();vTaskDelay(pdMS_TO_TICKS(5));}}
bool tasksStarted=false;
void setup(){
 frameMutex=xSemaphoreCreateMutex();cameraMutex=xSemaphoreCreateMutex();uartMutex=xSemaphoreCreateMutex();
 Serial.begin(115200);Serial2.begin(LINK_BAUD,SERIAL_8N1,UART_RX,UART_TX);
 prefs.begin("dragrace",false);gyroSignPref=prefs.getUChar("gs",1)?1:0;
 WiFi.mode(WIFI_AP);
 WiFi.setSleep(false); // no power-save pauses: the page polls every 0.5 s
 apReady=WiFi.softAP(WIFI_NAME,WIFI_PASS,1); // standard 2.4 GHz channel 1
 if(!apReady) apReady=WiFi.softAP(WIFI_NAME,WIFI_PASS,6); // safe retry
 web.on("/",HTTP_GET,sendPage);
 web.on("/status",HTTP_GET,sendStatus);
 web.on("/health",HTTP_GET,health);
 web.on("/start",HTTP_POST,startRace);
 web.on("/stop",HTTP_POST,stopRace);
 web.on("/clear",HTTP_POST,clearRaceLog);
 web.on("/gyro",HTTP_POST,gyroAction);
 web.on("/gyrosign",HTTP_POST,gyroSign);
 web.on("/framesize",HTTP_POST,framesizeAction);
 web.on("/log.csv",HTTP_GET,csvLog);
 web.on("/camera.csv",HTTP_GET,cameraCsv);
 web.on("/map.svg",HTTP_GET,svgMap);
 web.begin();
 preview.on("/frame",HTTP_GET,sendFrame);preview.begin();
 xTaskCreatePinnedToCore(previewTask,"preview",6144,nullptr,1,nullptr,0);
 bootIssue=apReady?"camera initialization pending":"Wi-Fi access point start failed";
 Serial.printf("Green/red access point %s: %s | http://192.168.4.1/ | /health\n",WIFI_NAME,apReady?"started":"FAILED");
}
void loop(){
 uartReceive();web.handleClient();
 if(!visionInitAttempted){
  visionInitAttempted=true;
  initVisionAndLogging();
  // Camera capture + colour analysis run in their own task: they take 100+ ms per frame and must never delay the web server.
  if(cameraReady&&xTaskCreatePinnedToCore(captureTask,"capture",8192,nullptr,1,nullptr,0)==pdPASS)tasksStarted=true;
  else if(cameraReady)bootIssue="capture task could not start";
 }
 // keep the Uno's gyro direction equal to the saved choice (the Uno forgets it at every reset)
 static uint32_t signSyncAt=0;
 if(unoIdleAndFresh()&&unoGS>=0&&unoGS!=(int)gyroSignPref&&uint32_t(millis()-signSyncAt)>1000){
  signSyncAt=millis();sendUno("{\"N\":206,\"GS\":%d}\n",(int)gyroSignPref);
 }
 uartReceive();web.handleClient();delay(2);
}
