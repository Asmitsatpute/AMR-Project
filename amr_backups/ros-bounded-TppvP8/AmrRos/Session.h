#pragma once
#include "Combined.h"

// Input is versioned so a legacy PWM/velocity bridge cannot arm this sketch.
struct Session {
  Combined pid;
  Ground limit;
  bool active=false,locked=false;
  const char *state="WAIT";
  uint32_t baseL=0,baseR=0;
  void stop(const char *reason) {
    pid.left=pid.right=pid.targetL=pid.targetR=0;
    active=false;locked=true;state=reason;
  }
  void check(uint32_t now,uint32_t l,uint32_t r,double gz,bool fresh,bool quiet) {
    if(active) {
      const char *fault=limit.check(now,int32_t(l-baseL),int32_t(r-baseR),gz,fresh);
      if(fault) stop(fault);
    } else if(!locked) state=quiet && fresh ? "READY":"WAIT";
  }
  void command(const char *s,uint32_t now,uint32_t l,uint32_t r,double gz) {
    char mode,extra;
    int a,b;
    if(locked) return;
    if(sscanf(s,"N1 %c %5d %5d %c",&mode,&a,&b,&extra)!=3 ||
       (mode!='V' && mode!='W')) {stop("FORMAT");return;}
    if(!a && !b) {if(active) stop("STOP");return;}
    bool turn=mode=='W';
    // 50 mm radius, 325 mm track: v<=60 mm/s, |w|<=100 mrad/s.
    if(turn ? (a!=-b || !b || b>325 || b< -325) :
       (a<=0 || b<=0 || a+b>2400 || a-b>650 || b-a>650)) {
      stop("RANGE");return;
    }
    const int direction=turn?(b>0?1:-1):0;
    if(active && (turn!=limit.turn || (turn && limit.right!=direction))) {
      stop("MODE");return;
    }
    if(!active && strcmp(state,"READY")) return;
    pid.targetL=a;pid.targetR=b;
    if(!active) {
      baseL=l;baseR=r;limit.arm(direction,now);
      pid.start(limit,now,gz);active=true;state="RUN";
    }
    limit.beat=now;
  }
};
