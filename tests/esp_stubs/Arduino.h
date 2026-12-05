#pragma once
#include <cstdint>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <algorithm>
#define PROGMEM
#define SERIAL_8N1 0
#define WIFI_AP 1
#define CONTENT_LENGTH_UNKNOWN ((size_t)-1)
#define LEDC_CHANNEL_0 0
#define LEDC_TIMER_0 0
#define PIXFORMAT_JPEG 1
#define ESP_OK 0
using std::min;
struct String:std::string{
 using std::string::string;
 String()=default;
 String(const std::string&s):std::string(s){}
 String(int v):std::string(std::to_string(v)){}
 String(unsigned v):std::string(std::to_string(v)){}
 String(long v):std::string(std::to_string(v)){}
 String(unsigned long v):std::string(std::to_string(v)){}
 int toInt() const{return std::atoi(c_str());}
};
inline String operator+(const String&a,const String&b){return String(static_cast<const std::string&>(a)+static_cast<const std::string&>(b));}
inline String operator+(const char*a,const String&b){return String(std::string(a)+static_cast<const std::string&>(b));}
inline String operator+(const String&a,const char*b){return String(static_cast<const std::string&>(a)+std::string(b));}
struct FakePort{
 std::string in,out;size_t pos=0;
 void begin(int,int=0,int=0,int=0){}
 int available(){return (int)(in.size()-pos);}
 int read(){return pos<in.size()?(unsigned char)in[pos++]:-1;}
 size_t write(const uint8_t*d,size_t n){out.append((const char*)d,n);return n;}
 void println(const char*s){out+=s;out+="\n";}
 void println(const String&s){out+=s;out+="\n";}
 void printf(const char*f,...){char b[400];va_list ap;va_start(ap,f);vsnprintf(b,sizeof b,f,ap);va_end(ap);out+=b;}
};
static FakePort Serial,Serial2;
typedef void* SemaphoreHandle_t;
#define pdMS_TO_TICKS(x) (x)
#define portMAX_DELAY 0xffffffffu
#define pdTRUE 1
#define pdPASS 1
inline SemaphoreHandle_t xSemaphoreCreateMutex(){static int m;return &m;}
inline int xSemaphoreTake(SemaphoreHandle_t,unsigned){return 1;}
inline void xSemaphoreGive(SemaphoreHandle_t){}
inline void vTaskDelay(int){}
inline int xTaskCreatePinnedToCore(void(*)(void*),const char*,int,void*,int,void*,int){return 1;}
inline uint32_t millis(){return 0;}
inline void delay(int){}
