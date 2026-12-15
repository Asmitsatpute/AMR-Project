#pragma once
#include <initializer_list>
#include "Ground.h"
#include "YawPID.h"
#include "Velocity.h"

// Ground validation only: one mode per arm. Wheel measurements never replace
// the chassis gyro during a turn. Both modes share the same stop path.
struct Combined {
  YawPID yaw;
  Wheel leftWheel,rightWheel;
  int left=0,right=0;
  uint32_t stamp=0;
  bool turn=false;

  void start(const Ground &trial,uint32_t now,double rate) {
    turn=trial.turn;
    left=right=0;
    stamp=now;
    if(turn) {
      yaw.start(now,trial.right,rate);
      left=yaw.left;right=yaw.right;
    } else {
      for(Wheel *w : {&leftWheel,&rightWheel}) {
        w->pid=WheelPID{};
        w->estimator.reset();
        w->prevTicks=w->prevEdges=0;
        w->pwm=0;w->speed=0;
      }
    }
  }
  bool update(const Ground &trial,uint32_t now,double rate,int dl,int dr,
              const EncoderTiming &lt,const EncoderTiming &rt,uint32_t us) {
    const uint32_t elapsed=now-stamp;
    left=right=0;
    if(turn!=trial.turn || !elapsed || elapsed>55 || !isfinite(rate)) return false;
    if(turn) {
      if(!yaw.update(now,trial.right,rate,trial.left*dl-trial.right*dr)) return false;
      left=yaw.left;right=yaw.right;
    } else {
      if(dl<0 || dr<0) return false;
      // A forward-only run aborts on any reversed count in Ground::check.
      // 60 mm/s / 50 mm radius = 1200 mrad/s on both wheels.
      const double dt=elapsed*.001;
      leftWheel.update(dl,dl,lt,us,dt,1200,false);
      rightWheel.update(dr,dr,rt,us,dt,1200,false);
      if(!isfinite(leftWheel.speed) || !isfinite(rightWheel.speed)) return false;
      left=leftWheel.pwm;right=rightWheel.pwm;
    }
    stamp=now;
    return true;
  }
};
