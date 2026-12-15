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
  int targetL=0,targetR=0;

  void start(const Ground &trial,uint32_t now,double rate) {
    turn=trial.turn;
    left=right=0;
    stamp=now;
    if(turn) {
      yaw.start(now,trial.right,rate,fabs(targetR)/3250.0);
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
      // Telemetry only: gyro, not wheel odometry, controls chassis yaw.
      leftWheel.update(dl,dl*trial.left,lt,us,elapsed*.001,0,false);
      rightWheel.update(dr,dr*trial.right,rt,us,elapsed*.001,0,false);
      yaw.target=fabs(targetR)/3250.0;
      if(!yaw.update(now,trial.right,rate,trial.left*dl-trial.right*dr)) return false;
      left=yaw.left;right=yaw.right;
    } else {
      if(dl<0 || dr<0) return false;
      // A forward-only run aborts on any reversed count in Ground::check.
      // Signed wheel targets in mrad/s (1200 at 60 mm/s straight).
      const double dt=elapsed*.001;
      leftWheel.update(dl,dl,lt,us,dt,targetL,false);
      rightWheel.update(dr,dr,rt,us,dt,targetR,false);
      if(!isfinite(leftWheel.speed) || !isfinite(rightWheel.speed)) return false;
      left=leftWheel.pwm;right=rightWheel.pwm;
    }
    stamp=now;
    return true;
  }
};
