#pragma once
extern int simTicks[16];
struct Adafruit_PWMServoDriver{Adafruit_PWMServoDriver(int){} void begin(){} void setPWMFreq(int){} void setPWM(int ch,int,int t){simTicks[ch]=t;}};
