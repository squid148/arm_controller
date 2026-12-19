#pragma once
#include <cstring>
struct EEPROMClass{unsigned char m[256]; EEPROMClass(){memset(m,0xFF,256);}
 template<class T> void get(int a,T&t){static_assert(sizeof(T)<=256,"");if(a+sizeof(T)>256){printf("EEPROM OVERFLOW %d+%zu\n",a,sizeof(T));exit(1);}memcpy(&t,m+a,sizeof(T));}
 template<class T> void put(int a,const T&t){if(a+sizeof(T)>256){printf("EEPROM OVERFLOW %d+%zu\n",a,sizeof(T));exit(1);}memcpy(m+a,&t,sizeof(T));}};
extern EEPROMClass EEPROM;
