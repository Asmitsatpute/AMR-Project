// Standalone ground calibration; no Nav2 or velocity commands.
#include "AmrWire32.h"
#include "Mpu6050.h"
#include "Combined.h"
Combined pid;
Mpu6050Reader<TwoWire> imu(Wire);
#include <Arduino.h>
#include <string.h>
volatile uint32_t leftTicks, rightTicks;
volatile EncoderTiming leftTime{},rightTime{};
void leftEdge() {
  int dir=digitalRead(4)?1:-1;
  recordEncoderEdge(leftTime,micros(),dir);
  leftTicks+=dir;
}
void rightEdge() {
  int dir=digitalRead(5)?-1:1;
  recordEncoderEdge(rightTime,micros(),dir);
  rightTicks+=dir;
}

void motor(int forward, int reverse, int enable, int pwm) {
  digitalWrite(enable, LOW);
  analogWrite(pwm < 0 ? forward : reverse, 0);
  analogWrite(pwm < 0 ? reverse : forward, abs(pwm));
  digitalWrite(enable, pwm ? HIGH : LOW);
}
void drive(int l, int r) {
  motor(6,9,7,l);
  motor(11,10,8,r);
}
void setup() {
  for(int pin=6;pin<=11;pin++) pinMode(pin,OUTPUT);
  analogWriteResolution(8);
  drive(0,0);
  for(int pin=2;pin<=5;pin++) pinMode(pin,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2),leftEdge,RISING);
  attachInterrupt(digitalPinToInterrupt(3),rightEdge,RISING);
  Wire.begin(); Wire.setClock(100000); Wire.setWireTimeout(3000,true);
  Serial.begin(115200);
}

Ground trial;
struct Row { int ms,l,r,gz,leftPwm,rightPwm; };
Row rows[160];
unsigned count;
uint32_t baseL,baseR,oldL,oldR,quiet,seq;
double bias=-.005346975;
bool active;
const char *result="BOOT";
void finish(const char *reason,uint32_t now,int l,int r,double rate) {
  drive(0,0);
  active=false;quiet=now;result=reason;
  rows[count++]={(int)(now-trial.begin),l,r,(int)lround(rate*1000),0,0};
}
void loop() {
  imu.poll(millis(),!active);
  noInterrupts();
  uint32_t l=leftTicks,r=rightTicks;
  const auto lt=snapshotEncoderTiming(leftTime),rt=snapshotEncoderTiming(rightTime);
  uint32_t us=micros();
  interrupts();
  uint32_t now=millis();
  bool fresh=imu.valid && now-imu.sampleMs<55 && isfinite(imu.reading.gz);
  double rate=fresh ? imu.reading.gz-bias : 0;
  if(!fresh || fabs(rate)>.025 || l!=oldL || r!=oldR) quiet=now;
  oldL=l;oldR=r;
  int dl=int32_t(l-baseL),dr=int32_t(r-baseR);
  if(active) {
    // No serial writes during motion. A single '+' renews the lease.
    const char *stop=trial.check(now,dl,dr,rate,fresh);
    if(!stop && Serial.available()) {
      if(Serial.read()!='+' || Serial.available()) stop="ABORT";
      else trial.beat=now;
    }
    if(stop) {finish(stop,now,dl,dr,rate);return;}
    if(seq!=imu.sequence) {
      seq=imu.sequence;
      if(count>=159) {finish("BUFFER",now,dl,dr,rate);return;}
      if(!pid.update(trial,now,rate,dl,dr,lt,rt,us)) {
        finish("FEEDBACK",now,dl,dr,rate);return;
      }
      int lp=pid.left,rp=pid.right;
      // Keep the bridge enabled across positive forward duty changes.
      const Row &prev=rows[count-1];
      if(prev.leftPwm!=lp) {
        if(!trial.turn && prev.leftPwm>0 && lp>0) analogWrite(6,lp);
        else motor(6,9,7,lp);
      }
      if(prev.rightPwm!=rp) {
        if(!trial.turn && prev.rightPwm>0 && rp>0) analogWrite(11,rp);
        else motor(11,10,8,rp);
      }
      rows[count++]={(int)(now-trial.begin),dl,dr,(int)lround(rate*1000),lp,rp};
    }
    return;
  }
  static char s[10];
  static unsigned n;
  static uint32_t first;
  if(!Serial.available()) return;
  char c=Serial.read();
  if(!n && c=='+') return;
  if(!n) first=now;
  if(c!='\n') {if(n<sizeof(s)) s[n++]=c;return;}
  unsigned size=n;n=0;
  bool ready=fresh && now-quiet>=1500;
  char out[112];
  if(size==1 && s[0]=='?') {
    snprintf(out,sizeof(out),"COMBINED2 %s %s %ld %ld %ld %lu %u 0 0",
      ready?"IDLE":"WAIT",result,(long)int32_t(l),(long)int32_t(r),
      (long)lround(rate*1000),(unsigned long)imu.sequence,count);
    Serial.println(out);return;
  }
  if(size==1 && s[0]=='D') {
    for(unsigned i=0;i<count;i++) {
      Row &v=rows[i];
      snprintf(out,sizeof(out),"%d %d %d %d %d %d",v.ms,v.l,v.r,v.gz,v.leftPwm,v.rightPwm);
      Serial.println(out);
    }
    Serial.println("END"); return;
  }
  if(!ready || now-first>100 || Serial.available()) return;
  if(size==5 && !memcmp(s,"CLEAR",5)) {
    trial=Ground{};count=0;result="CLEAR";quiet=now;return;
  }
  if(!trial.arm(s,size,now)) return;
  noInterrupts();
  baseL=leftTicks;baseR=rightTicks;
  resetEncoderTiming(leftTime);resetEncoderTiming(rightTime);
  interrupts();
  seq=imu.sequence;count=1;
  pid.start(trial,now,rate);
  rows[0]={0,0,0,(int)lround(rate*1000),pid.left,pid.right};
  active=true;drive(pid.left,pid.right);
}
