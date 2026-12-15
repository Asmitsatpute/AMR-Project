#include "AmrWire32.h"
#include "Mpu6050.h"
Mpu6050Reader<TwoWire> imu(Wire);
#include "Velocity.h"
Wheel leftWheel, rightWheel;
Targets targets;
void leftEdge() { leftWheel.edge(digitalRead(4) ? 1 : -1, micros()); }
void rightEdge() { rightWheel.edge(digitalRead(5) ? -1 : 1, micros()); }

void motor(int forward, int reverse, int enable, int pwm) {
  analogWrite(pwm < 0 ? forward : reverse, 0);
  analogWrite(pwm < 0 ? reverse : forward, abs(pwm));
  digitalWrite(enable, pwm != 0 ? HIGH : LOW);
}

void drive(int left, int right) {
  motor(6, 9, 7, left);
  motor(11, 10, 8, right); // Right bridge LPWM is forward.
}

void setup() {
  for (int pin=6; pin<=11; ++pin) pinMode(pin, OUTPUT);
  analogWriteResolution(8);
  drive(0, 0);
  for (int pin=2; pin<=5; ++pin) pinMode(pin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2), leftEdge, RISING);
  attachInterrupt(digitalPinToInterrupt(3), rightEdge, RISING);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);
  Serial.begin(115200);
}

void stopDrive() {
  leftWheel.pid = rightWheel.pid = WheelPID{};
  leftWheel.pwm = rightWheel.pwm = 0;
  drive(0,0);
}

void control(uint32_t now) {
  static uint32_t last;
  const uint32_t elapsed=now-last;
  if (elapsed<20) return;
  last=now;
  noInterrupts();
  const uint32_t l=leftWheel.ticks, r=rightWheel.ticks, le=leftWheel.edges, re=rightWheel.edges;
  const auto lt=snapshotEncoderTiming(leftWheel.timing);
  const auto rt=snapshotEncoderTiming(rightWheel.timing);
  const uint32_t us=micros();
  interrupts();
  leftWheel.update(l,le,lt,us,elapsed*.001,targets.left,targets.spin);
  rightWheel.update(r,re,rt,us,elapsed*.001,targets.right,targets.spin);
  drive(leftWheel.pwm,rightWheel.pwm);
}

void loop() {
  static char line[32];
  static size_t used;
  static uint32_t lastReport;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n') {
      if (used < sizeof(line)) line[used++] = c;
      continue;
    }
    if (used < sizeof(line)) {
      line[used] = 0;
      if (targets.accept(line,millis()) && !targets.left && !targets.right) stopDrive();
    }
    used = 0;
  }
  uint32_t now = millis();
  targets.expire(now);
  if (!targets.left && !targets.right && (leftWheel.pwm || rightWheel.pwm)) stopDrive();
  control(now);
  imu.poll(now, true);
  if (now-lastReport < 50) return;
  lastReport = now;
  noInterrupts();
  int32_t l = leftWheel.ticks, r = rightWheel.ticks;
  interrupts();
  Serial.print("E "); Serial.print(l); Serial.print(' '); Serial.println(r);
  // Target pair, estimated pair (mrad/s), then signed applied PWM pair.
  Serial.print("P");
  for (int value : {targets.left,targets.right,(int)lround(leftWheel.speed*1000),
                    (int)lround(rightWheel.speed*1000),leftWheel.pwm,rightWheel.pwm}) {
    Serial.print(' '); Serial.print(value);
  }
  Serial.println();
  if (imu.valid) {
    const auto &v = imu.reading;
    Serial.print("I");
    for (double a : {v.ax,v.ay,v.az,v.gx,v.gy,v.gz}) {
      Serial.print(' '); Serial.print(a, 6);
    }
    Serial.println();
  }
}
