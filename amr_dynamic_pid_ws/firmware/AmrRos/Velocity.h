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

// Forward-only combined trials. Command actual PWM duty, not alternating
// whole 20 ms drive/coast frames. Stop/fault paths bypass this ramp.
struct WheelPID {
  double integral=0, previous=0, duty=0;
  bool tracking=false;
  int step(int targetMilli,double speed,bool spin,double dt,bool periodValid) {
    if(targetMilli<=0 || spin || !isfinite(speed) || !(dt>0 && dt<=.055)) {
      *this=WheelPID{};
      return 0;
    }
    // Ramp to the measured breakaway duty without winding up while stopped.
    // The first isolated tick is not a reliable period measurement.
    const double scale=targetMilli/1200.;
    double request=15*fmin(1.,scale);
    if(periodValid) {
      const double error=targetMilli*.001-speed;
      const double derivative=tracking?(speed-previous)/dt:0;
      previous=speed; tracking=true;
      // Initial feedforward near previous mean duty; tune under ground load.
      const double base=fmin(18.,13.5*scale)+3.5*error-.05*derivative;
      const double next=integral+5*error*dt;
      if((base+next<=20 || error<0) && (base+next>=0 || error>0))
        integral=fmin(6.,fmax(-6.,next));
      request=fmin(20.,fmax(0.,base+integral));
    }
    const double delta=fmin(2.,100*dt);
    duty=fmax(duty-delta,fmin(duty+delta,request));
    return (int)lround(duty);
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
    pwm=pid.step(target,speed,spin,dt,sample.periodValid);
  }
};
