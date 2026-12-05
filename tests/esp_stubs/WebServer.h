#pragma once
#include <functional>
#include "Arduino.h"
#define HTTP_GET 0
#define HTTP_POST 1
class FakeClient{public:size_t write(const unsigned char*,size_t n){return n;} };
class WebServer{
public:
 explicit WebServer(int){}
 void on(const char*,int,std::function<void()> ){}
 void send(int,const char*,const char*){}
 void send(int,const char*,const String&){}
 void send_P(int,const char*,const char*){}
 void setContentLength(size_t){}
 void sendHeader(const char*,const char*){}
 void sendContent(const String&){}
 void sendContent(const char*){}
 FakeClient client(){return {};}
 String arg(const char*){return String("1");}
 void begin(){}
 void handleClient(){}
};
