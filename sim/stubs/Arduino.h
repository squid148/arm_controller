#pragma once
#include <string>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <deque>
#include <algorithm>
typedef uint8_t byte;
#define HIGH 1
#define LOW 0
#define INPUT_PULLUP 2
#define OUTPUT 1
#define RISING 3
#define HEX 16
#define DEG_TO_RAD 0.017453292519943295f
#define RAD_TO_DEG 57.29577951308232f
using std::isnan; using std::max;
template<class T,class A,class B> T constrain(T x,A a,B b){return x<a?a:(x>b?b:x);}
inline long map(long x,long a,long b,long c,long d){return (x-a)*(d-c)/(b-a)+c;}
extern unsigned long simMs; inline unsigned long millis(){return simMs;}
inline void delay(unsigned long d){simMs+=d;}
extern int simPin2; inline int digitalRead(int p){return p==2?simPin2:0;}
inline void digitalWrite(int,int){} inline void pinMode(int,int){}
inline int digitalPinToInterrupt(int p){return p;}
inline void attachInterrupt(int,void(*)(),int){}
inline bool isDigit(char c){return c>='0'&&c<='9';}
class String { public: std::string s;
  String(){} String(const char*c):s(c){} String(const std::string&x):s(x){}
  unsigned int length()const{return s.size();}
  int indexOf(char c,unsigned from=0)const{auto p=s.find(c,from);return p==std::string::npos?-1:(int)p;}
  String substring(unsigned a)const{return a>=s.size()?String(""):String(s.substr(a));}
  String substring(unsigned a,unsigned b)const{return String(s.substr(a,b-a));}
  void trim(){size_t a=s.find_first_not_of(" \t\r\n");size_t b=s.find_last_not_of(" \t\r\n");s=(a==std::string::npos)?"":s.substr(a,b-a+1);}
  void toLowerCase(){for(auto&c:s)c=tolower(c);}
  char charAt(unsigned i)const{return s[i];}
  bool startsWith(const char*p)const{return s.rfind(p,0)==0;}
  float toFloat()const{return atof(s.c_str());} long toInt()const{return atol(s.c_str());}
  bool operator==(const char*o)const{return s==o;}
};
class Print { public: virtual size_t write(uint8_t c)=0;
  void print(const char*t){while(*t)write(*t++);} void print(char c){write(c);}
  void print(const String&t){print(t.s.c_str());}
  void print(float f,int d=2){char b[32];snprintf(b,32,"%.*f",d,f);print(b);}
  void print(double f,int d=2){print((float)f,d);}
  void print(int v,int base=10){char b[32];snprintf(b,32,base==16?"%X":"%d",v);print(b);}
  void print(unsigned v,int base=10){print((int)v,base);} void print(long v){print((int)v);} void print(unsigned long v){print((int)v);}
  void print(byte v,int base){print((int)v,base);}
  template<class T> void println(T v){print(v);print("\n");}
  template<class T> void println(T v,int d){print(v,d);print("\n");}
  void println(){print("\n");}
};
class Stream: public Print{public: virtual int available()=0; virtual int read()=0;};
class SimSerial: public Stream { public: std::deque<char> in; std::string out; const char* name;
  SimSerial(const char*n):name(n){}
  void begin(long){} int available(){return in.size();} int read(){char c=in.front();in.pop_front();return c;}
  size_t write(uint8_t c){out+=(char)c;return 1;}
};
extern SimSerial Serial, Serial1;
