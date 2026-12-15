#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "SpeedEstimator.h"

// V = translation/arc, W = spin. Signed wheel targets in milliradians/s.
// Neither prefix is a direct-PWM command in AmrSerial.
struct Targets {
  int left=0, right=0;
  bool spin=false;
  uint32_t stamp=0;
  bool accept(const char *line, uint32_t now) {
    char mode, extra;
    int l, r;
    if (sscanf(line,"%c %5d %5d %c",&mode,&l,&r,&extra)!=3) return false;
    if (mode!='V' && mode!='W') return false;
    if (l < -3000 || l > 3000 || r < -3000 || r > 3000) return false;
    if (mode=='W' ? (l != -r || l < -1463 || l > 1463) : (l*r < 0)) return false;
    left=l; right=r; spin=mode=='W'; stamp=now;
    return true;
  }
  void expire(uint32_t now) {
    if (now-stamp >= 500) left=right=0;
  }
};

// One instance for each rear encoder / motor pair. Gains are starting values,
// not measured motor constants. Derivative on filtered speed, not setpoint.
struct WheelPID {
  double integral=0, previous=0, residual=0;
  int lastMode=0;
  int step(int targetMilli, double measured, bool spin, double dt) {
    if (!targetMilli || !isfinite(measured) || dt<=0) {
      *this = WheelPID{};
      return 0;
    }
    const int sign = targetMilli>0 ? 1 : -1;
    const int mode = sign * (spin ? 2 : 1);
    const double speed = sign*measured;
    if (mode != lastMode) {
      integral=residual=0; previous=speed; lastMode=mode;
    }
    const double target = sign*targetMilli*.001;
    const double error = target-speed;
    const int floorPwm=spin ? 45 : 20, ceiling=spin ? 65 : 45;
    const double feedforward = spin ? 40+7*target : 8.5*target;
    // Translation only: stronger speed correction with derivative damping.
    const double kp = spin ? 2.5 : 6.0;
    const double kd = spin ? .025 : .125;
    const double ki = spin ? 5.0 : 7.0;
    const double base = feedforward + kp*error - kd*(speed-previous)/dt;
    previous=speed;
    const double proposed=integral + ki*error*dt;
    if ((base+proposed <= ceiling || error<0) && (base+proposed >= 0 || error>0))
      integral=fmax(-ceiling,fmin(ceiling,proposed));
    // Below minimum drive, distribute whole floor-PWM intervals among coast
    // intervals instead of silently forcing continuous minimum motor output.
    double effort=fmax(0.,fmin(ceiling,base+integral));
    if (effort < floorPwm) {
      residual+=effort;
      if (residual < floorPwm) return 0;
      residual-=floorPwm;
      return sign*floorPwm;
    }
    residual=0;
    return sign*(int)(effort+.5);
  }
};

struct Wheel {
  volatile uint32_t ticks=0, edges=0;
  volatile EncoderTiming timing{};
  uint32_t prevTicks=0, prevEdges=0;
  HybridSpeedEstimator estimator;
  WheelPID pid;
  double speed=0;
  int pwm=0;
  void edge(int8_t direction, uint32_t us) {
    recordEncoderEdge(timing,us,direction);
    ticks+=direction;
    ++edges;
  }
  void update(uint32_t count,uint32_t total,const EncoderTiming &sample,
              uint32_t us,double dt,int target,bool spin) {
    const SpeedEstimatorConfig cfg{100,200,20,12};
    speed=estimator.update(sample,total-prevEdges,(int32_t)(count-prevTicks),dt,us,cfg);
    prevTicks=count; prevEdges=total;
    pwm=pid.step(target,speed,spin,dt);
  }
};
