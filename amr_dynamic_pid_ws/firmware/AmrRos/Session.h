#pragma once
#include "Combined.h"

// Input is versioned so a legacy PWM/velocity bridge cannot arm this sketch.
struct Session {
  Combined pid;
  Ground limit;
  bool active=false,locked=false;
  const char *state="WAIT";
  uint32_t baseL=0,baseR=0,stoppedAt=0;
  bool started=false;
  int faultL=0,faultR=0,faultPwmL=0,faultPwmR=0;
  void pause(uint32_t now) {
    pid.left=pid.right=pid.targetL=pid.targetR=0;
    active=false;stoppedAt=now;state="WAIT";
  }
  void stop(const char *reason) {
    if(locked) return;
    faultL=pid.targetL;faultR=pid.targetR;
    faultPwmL=pid.left;faultPwmR=pid.right;
    pid.left=pid.right=pid.targetL=pid.targetR=0;
    active=false;locked=true;state=reason;
  }
  void check(uint32_t now,uint32_t l,uint32_t r,double gz,bool fresh,bool quiet) {
    if(active) {
      const char *fault=limit.check(now,int32_t(l-baseL),int32_t(r-baseR),gz,fresh,pid.targetL,pid.targetR);
      if(fault) stop(fault);
    } else if(!locked) state=quiet && fresh && (!started || now-stoppedAt>=250) ? "READY":"WAIT";
  }
  void command(const char *s,uint32_t now,uint32_t l,uint32_t r,double gz) {
    char mode,extra;
    int a,b;
    if(locked) return;
    if(sscanf(s,"N1 %c %5d %5d %c",&mode,&a,&b,&extra)!=3 ||
       (mode!='V' && mode!='W')) {stop("FORMAT");return;}
    if(!a && !b) {if(active) pause(now);return;}
    bool turn=mode=='W';
    // 50 mm radius, 325 mm track: v<=120 mm/s, |w|<=200 mrad/s. Individual wheels <=3 rad/s.
    if(turn ? (a!=-b || !b || b>650 || b< -650) :
       (a<=0 || b<=0 || a>3000 || b>3000 || a+b>4800 || a-b>1300 || b-a>1300)) {
      stop("RANGE");return;
    }
    const int direction=turn?(b>0?1:-1):0;
    if(active && (turn!=limit.turn || (turn && limit.right!=direction))) {
      // Stop before changing direction. Never queue a command to restart.
      pause(now);return;
    }
    if(!active && strcmp(state,"READY")) return;
    pid.targetL=a;pid.targetR=b;
    if(!active) {
      baseL=l;baseR=r;limit.arm(direction,now);
      pid.start(limit,now,gz);started=active=true;state="RUN";
    }
    limit.beat=now;
  }
};
