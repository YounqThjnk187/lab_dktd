#pragma once
#include <stdint.h>
#include <cstdio>
#include <string>
#include <stdexcept>
#include <algorithm>
constexpr int HIGH=1,LOW=0,INPUT=0,INPUT_PULLUP=2,ADC_11db=3;
inline uint32_t simMs=0, fedAt=0; inline bool subscribed=false,button=true; inline int adc[4]={1200,1200,1200,1200}; inline unsigned duties[64]={};
struct Timeout{};
inline uint32_t millis(){return simMs;}
inline void delay(unsigned n){simMs+=n;if(subscribed&&simMs-fedAt>=3000)throw Timeout{};}
inline void delayMicroseconds(unsigned){}
inline int analogRead(int p){return adc[p==34?0:p==35?1:p==32?2:3];}
inline void analogReadResolution(int){} inline void analogSetAttenuation(int){} inline void pinMode(int,int){} inline int digitalRead(int){return button?HIGH:LOW;}
inline bool ledcAttach(int,int,int){return true;} inline double ledcSetup(int,int f,int){return f;} inline void ledcAttachPin(int,int){} inline bool ledcWrite(int p,unsigned d){duties[p]=d;return true;}
template<class T> T constrain(T x,T a,T b){return std::min(std::max(x,a),b);}
struct SerialMock{std::string q;void begin(int){} template<class... A>void printf(const char*f,A...a){std::printf(f,a...);}void println(const char*s){std::puts(s);}int available(){return q.size();}char read(){char c=q.front();q.erase(0,1);return c;}}; inline SerialMock Serial;
