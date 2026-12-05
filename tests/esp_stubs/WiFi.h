#pragma once
struct FakeWiFi{
 void setSleep(bool){}
 void mode(int){}
 bool softAP(const char*,const char*,int){return true;}
};
static FakeWiFi WiFi;
