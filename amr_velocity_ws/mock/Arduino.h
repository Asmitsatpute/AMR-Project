#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <cassert>
constexpr int LOW=0,HIGH=1,OUTPUT=2,INPUT_PULLUP=3,RISING=4;
int digitalPinToInterrupt(int pin){return pin;}
int pins[12]; uint32_t clockMs;
uint32_t millis(){return clockMs;}
void digitalWrite(int i,int x){pins[i]=x;}
void analogWrite(int i,int x){pins[i]=x;}
int digitalRead(int i){return pins[i];}
void analogWriteResolution(int){} void pinMode(int,int){} void noInterrupts(){} void interrupts(){} void attachInterrupt(int,void(*)(),int){}
struct {std::string in,out; void begin(int){} bool available(){return !in.empty();} char read(){char c=in.front();in.erase(0,1);return c;} void println(const char*s){out=s;}} Serial;
