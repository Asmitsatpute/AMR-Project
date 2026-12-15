#pragma once
#include <math.h>
#include <stdint.h>

// Only the gyro closes the yaw-rate loop. Tick lead is a bounded side trim,
// not an estimate of chassis angular velocity on a skid-steer platform.
struct YawPID {
  double target=.100; // rad/s magnitude
  double filtered=0,integral=0,base=40;
  uint32_t stamp=0;
  int left=0,right=0;

  // Hold the measured breakaway duty above 0.1 rad/s and let feedback
  // add effort. Unbounded linear scaling would start at PWM 80 at 0.2.
  double feedforward() const { return 40*fmin(1.,target/.1); }

  void start(uint32_t now,int direction,double gz,double requested) {
    *this=YawPID{};
    target=requested;
    stamp=now;filtered=direction*gz;
    base=feedforward();
    left=-direction*(int)lround(base); right=-left;
  }

  bool update(uint32_t now,int direction,double gz,int lead) {
    const uint32_t ms=now-stamp;
    if(!ms || ms>55 || !isfinite(gz) || fabs(gz)>.85 ||
       (direction!=1 && direction!=-1) || lead>5 || lead< -5) {
      left=right=0;return false;
    }
    stamp=now;
    const double dt=ms*.001;
    const double previous=filtered;
    filtered+=(direction*gz-filtered)*dt/(.060+dt);
    const double error=target-filtered;
    // Provisional gains, PWM per rad/s. Derivative on filtered measurement.
    const double pd=feedforward()+22*error-.35*(filtered-previous)/dt;
    const double next=integral+35*error*dt;
    if((pd+next<=45 || error<0) && (pd+next>=0 || error>0))
      integral=fmin(5.,fmax(-5.,next));
    const double request=fmin(45.,fmax(0.,pd+integral));
    // Limit increases, but allow immediate reduction on overspeed.
    base=fmin(base+25*dt,request);
    if(filtered>target+.10) base=0;
    const int common=(int)lround(base);
    int faster=common,slower=common;
    const int gap=lead<0 ? -lead:lead;
    const int trim=gap>1 ? gap-1 : 0;
    // Below target, help the lagging wheel instead of starving the other.
    // Above target, trim the leader. Never exceed the tested PWM 45.
    if(error>.005 && common>0) slower=common+trim>45?45:common+trim;
    else if(error<-.005) faster=common>trim?common-trim:0;
    left=-direction*(lead>0?faster:slower);
    right=direction*(lead>0?slower:faster);
    return true;
  }
};
