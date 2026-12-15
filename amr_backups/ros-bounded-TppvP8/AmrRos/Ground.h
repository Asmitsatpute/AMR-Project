#pragma once
#include <stdint.h>
#include <math.h>
#include <string.h>

// One bounded segment per explicit arm. Refreshes never reset safety limits.
struct Ground {
  int left=0,right=0;
  uint32_t begin=0,beat=0,last=0,lastL=0,lastR=0;
  int prevL=0,prevR=0;
  double yaw=0;
  bool turn=false;
  void arm(int direction,uint32_t now) {
    *this=Ground{};
    turn=direction!=0;right=turn?direction:1;left=turn?-direction:1;
    begin=beat=last=lastL=lastR=now;
  }
  const char *check(uint32_t now,int dl,int dr,double rate,bool fresh) {
    if(now-begin>=3000) return "TIME";
    if(now-beat>=180) return "LINK";
    if(!fresh || !isfinite(rate) || now-last>60) return "IMU";
    yaw+=rate*(now-last)*.001;last=now;
    if(fabs(rate)>(turn?.85:.35) || fabs(yaw)>(turn?.35:.10)) return "YAW";
    if(turn && yaw*right<-.035) return "REVERSE";
    int l=dl*left,r=dr*right;
    if(l<prevL || r<prevR) return "SIGN";
    if(l>=(turn?32:55) || r>=(turn?32:55)) return "TRAVEL";
    if(l-r>5 || r-l>5) return "UNEVEN";
    if(l!=prevL) lastL=now;
    if(r!=prevR) lastR=now;
    prevL=l;prevR=r;
    if(now-lastL>=550 || now-lastR>=550) return "STALL";
    if(turn && now-begin>=900 && fabs(yaw)<.015) return "NO_TURN";
    return nullptr;
  }
};
