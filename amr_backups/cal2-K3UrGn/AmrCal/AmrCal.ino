// Raised-wheel breakaway probe only. No ROS commands, PID, or automatic sweep.
#include <Arduino.h>
#include <string.h>
volatile uint32_t leftTicks, rightTicks;
void leftEdge() { leftTicks += digitalRead(4) ? 1 : -1; }
void rightEdge() { rightTicks += digitalRead(5) ? -1 : 1; }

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
uint32_t started, quietSince, lastL, lastR, baseL, baseR;
int signL, signR, power;
bool running;
const char *result="BOOT";
uint32_t duration;
void setup() {
  for(int pin=6;pin<=11;pin++) pinMode(pin,OUTPUT);
  analogWriteResolution(8);
  drive(0,0);
  for(int pin=2;pin<=5;pin++) pinMode(pin,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2),leftEdge,RISING);
  attachInterrupt(digitalPinToInterrupt(3),rightEdge,RISING);
  Serial.begin(115200);
  quietSince=millis();
}
void finish(const char *reason) {
  drive(0,0);
  running=false;
  quietSince=millis();
  duration=quietSince-started;
  result=reason;
}
void loop() {
  static char line[9];
  static unsigned used;
  static uint32_t first;
  noInterrupts();
  uint32_t l=leftTicks, r=rightTicks;
  interrupts();
  uint32_t now=millis();
  if(l!=lastL || r!=lastR) quietSince=now;
  lastL=l; lastR=r;
  int32_t dl=int32_t(l-baseL), dr=int32_t(r-baseR);
  if(running) {
    // Never block on serial output while driving. Any incoming byte aborts.
    if(Serial.available()) finish("ABORT");
    else if(now-started>=350) finish("TIME");
    else if(dl*signL<0 || dr*signR<0) finish("SIGN");
    else if(abs(dl)>=6 || abs(dr)>=6) finish("LIMIT");
    else if(abs(dl)>=3 && abs(dr)>=3) finish("BOTH");
    return;
  }
  if(!Serial.available()) return;
  char c=Serial.read();
  if(!used) first=now;
  if(c!='\n') {
    if(used<sizeof(line)) line[used++]=c;
    return;
  }
  unsigned n=used; used=0;
  if(n==1 && line[0]=='?') {
    // Idle-only: state, previous result, signed requested PWM, elapsed ms,
    // signed tick changes including coast, current outputs, absolute ticks.
    char out[120];
    snprintf(out,sizeof(out),"CAL2 %s %s %d %d %lu %ld %ld 0 0 %ld %ld",
      now-quietSince>=1000 ? "READY":"WAIT",result,signL*power,signR*power,
      (unsigned long)duration,(long)dl,(long)dr,(long)int32_t(l),(long)int32_t(r));
    Serial.println(out);
    return;
  }
  // Exact single pulse: CAL F 08 (forward), L (CCW), R (CW). Forward 01..25; turns 01..50.
  if(n!=8 || now-first>100 || now-quietSince<1000 || Serial.available() ||
     memcmp(line,"CAL ",4) || line[5]!=' ' ||
     (line[4]!='F' && line[4]!='L' && line[4]!='R') ||
     line[6]<'0'||line[6]>'9'||line[7]<'0'||line[7]>'9') return;
  int value=10*(line[6]-'0')+line[7]-'0';
  const int maxPwm = line[4]=='F' ? 25 : 50;
  if(value<1 || value>maxPwm) return;
  power=value; signL=line[4]=='L' ? -1:1; signR=line[4]=='R' ? -1:1;
  baseL=l; baseR=r; started=now; running=true;
  drive(signL*power,signR*power);
}
