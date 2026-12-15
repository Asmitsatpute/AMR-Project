#include "AmrWire32.h"
#include "Mpu6050.h"
#include "Session.h"
Session session;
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


uint32_t quiet,seq,oldL,oldR;
int lastLP,lastRP;
void applyOutputs() {
  const int lp=session.pid.left,rp=session.pid.right;
  if(lp!=lastLP) {
    if(!session.limit.turn && lp>0 && lastLP>0) analogWrite(6,lp);
    else motor(6,9,7,lp);
  }
  if(rp!=lastRP) {
    if(!session.limit.turn && rp>0 && lastRP>0) analogWrite(11,rp);
    else motor(11,10,8,rp);
  }
  lastLP=lp;lastRP=rp;
}

// UNO R4 WiFi Serial is UART, whose inherited availableForWrite() always
// returns zero. Use the single-byte path as in the tested calibration sketch;
// back-to-back UART block writes lost every eighth byte on this board.
void report(uint32_t now,uint32_t l,uint32_t r,bool fresh) {
  static uint32_t last;
  static char frame[240];
  static int used=0,sent=0;
  if(sent==used && now-last>=50) {
    last=now;
    const auto &p=session.pid;
    const auto &v=imu.reading;
    int n=snprintf(frame,sizeof(frame),
      "R2 %s %ld %ld %d %d %ld %ld %d %d %d %ld %ld %ld %ld %ld %ld %d %d %d %d %d %d %d\n",
      session.state,(long)int32_t(l),(long)int32_t(r),p.targetL,p.targetR,
      session.active?lround(p.leftWheel.speed*1000):0L,session.active?lround(p.rightWheel.speed*1000):0L,p.left,p.right,
      fresh?1:0,lround(v.ax*1e6),lround(v.ay*1e6),lround(v.az*1e6),
      lround(v.gx*1e6),lround(v.gy*1e6),lround(v.gz*1e6),
      session.limit.recentL,session.limit.recentR,session.limit.expectedMilliTicks,
      session.faultL,session.faultR,session.faultPwmL,session.faultPwmR);
    if(n>0 && n<(int)sizeof(frame)) {used=n;sent=0;}
  }
  if(sent<used) {
    sent+=Serial.write((uint8_t)frame[sent]);
  }
}

void loop() {
  imu.poll(millis(),!session.active);
  noInterrupts();
  uint32_t l=leftTicks,r=rightTicks;
  const auto lt=snapshotEncoderTiming(leftTime),rt=snapshotEncoderTiming(rightTime);
  uint32_t us=micros();
  interrupts();
  uint32_t now=millis();
  bool fresh=imu.valid && now-imu.sampleMs<55 && isfinite(imu.reading.gz);
  double rate=fresh ? imu.reading.gz+.005346975 : 0;
  if(!fresh || fabs(rate)>.025 || l!=oldL || r!=oldR) quiet=now;
  oldL=l;oldR=r;
  session.check(now,l,r,rate,fresh,now-quiet>=(session.started?250u:1500u));
  static char line[32];
  static unsigned n;
  static uint32_t first;
  if(Serial.available()) {
    char c=Serial.read();
    if(!n) first=now;
    if(c=='\n') {
      if(now-first>100 || n>=sizeof(line)) session.stop("FORMAT");
      else {
        line[n]=0;
        bool running=session.active;
        session.command(line,now,l,r,rate);
        if(!running && session.active) {
          noInterrupts();
          resetEncoderTiming(leftTime);resetEncoderTiming(rightTime);
          interrupts();
          seq=imu.sequence;
        }
      }
      n=0;
    } else if(n<sizeof(line)) {
      if(c<' ' || c>'~') n=sizeof(line);
      else line[n++]=c;
    }
  }
  if(session.active && seq!=imu.sequence) {
    seq=imu.sequence;
    if(!session.pid.update(session.limit,now,rate,int32_t(l-session.baseL),
                           int32_t(r-session.baseR),lt,rt,us)) session.stop("FEEDBACK");
  }
  applyOutputs();
  report(now,l,r,fresh);
}
