#include "AmrWire32.h"
#include "Mpu6050.h"
Mpu6050Reader<TwoWire> imu(Wire);
volatile uint32_t leftTicks, rightTicks;
void leftEdge() { leftTicks += digitalRead(4) ? 1 : -1; }
void rightEdge() { rightTicks += digitalRead(5) ? -1 : 1; }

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

int bounded(int pwm, bool turn) {
  if (!pwm) return 0;
  int magnitude = constrain(abs(pwm), turn ? 45 : 20, turn ? 65 : 45);
  return pwm < 0 ? -magnitude : magnitude;
}

void loop() {
  static char line[32];
  static size_t used;
  static uint32_t lastCommand, lastReport;
  static bool driving;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n') {
      if (used < sizeof(line)) line[used++] = c;
      continue;
    }
    if (used < sizeof(line)) {
      line[used] = 0;
      int l, r;
      char mode, extra;
      if (sscanf(line, "%c %4d %4d %c", &mode, &l, &r, &extra)==3 &&
          (mode=='D' || mode=='T')) {
        drive(bounded(l, mode=='T'), bounded(r, mode=='T'));
        lastCommand = millis();
        driving = l || r;
      }
    }
    used = 0;
  }
  uint32_t now = millis();
  if (driving && now-lastCommand >= 500) {
    drive(0, 0);
    driving = false;
  }
  imu.poll(now, true);
  if (now-lastReport < 50) return;
  lastReport = now;
  noInterrupts();
  int32_t l = leftTicks, r = rightTicks;
  interrupts();
  Serial.print("E "); Serial.print(l); Serial.print(' '); Serial.println(r);
  if (imu.valid) {
    const auto &v = imu.reading;
    Serial.print("I");
    for (double a : {v.ax,v.ay,v.az,v.gx,v.gy,v.gz}) {
      Serial.print(' '); Serial.print(a, 6);
    }
    Serial.println();
  }
}
