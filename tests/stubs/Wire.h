#pragma once
#include <stdint.h>
struct TestWire {
 void begin(){}
 void end(){}
 void setWireTimeout(unsigned long,bool){}
 void beginTransmission(uint8_t){}
 void write(uint8_t){}
 uint8_t endTransmission(bool=true){return 0;}
 uint8_t requestFrom(uint8_t,uint8_t n){return n;}
 int read(){return 0;}
};
static TestWire Wire;
