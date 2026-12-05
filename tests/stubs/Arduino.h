#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <string>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define INPUT_PULLUP 2
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define PI 3.14159265358979323846
#define constrain(x,a,b) ((x)<(a)?(a):((x)>(b)?(b):(x)))
#define _BV(x) (1u<<(x))
#define COM1B1 5
#define WGM11 1
#define WGM12 3
#define WGM13 4
#define CS11 1
static uint8_t TCCR1A,TCCR1B;
static uint16_t ICR1,OCR1B;
static uint32_t test_ms=2000;
inline uint32_t millis(){return test_ms;}
inline void delay(unsigned long ms){test_ms+=ms;}
inline void delayMicroseconds(unsigned long){}
inline void pinMode(int,int){}
inline void digitalWrite(int,int){}
inline int digitalRead(int){return HIGH;}
inline void analogWrite(int,int){}
inline int analogRead(int){return 900;}
inline unsigned long pulseIn(int,int,unsigned long){return 5800;}
struct TestSerial {
 std::string in,out;size_t pos=0;
 void begin(long){}
 int available(){return (int)(in.size()-pos);}
 int read(){return pos<in.size()?(uint8_t)in[pos++]:-1;}
 int availableForWrite(){return 64;}
 size_t write(uint8_t c){out+=(char)c;return 1;}
 size_t write(const uint8_t*data,size_t len){out.append((const char*)data,len);return len;}
 void feed(const char*data){in+=data;}
};
static TestSerial Serial;
