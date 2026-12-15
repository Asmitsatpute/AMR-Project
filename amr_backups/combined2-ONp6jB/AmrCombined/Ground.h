#pragma once
#include <stdint.h>
#include <math.h>
#include <string.h>

// One bounded trial per explicit arm: straight 60 mm/s or yaw 100 mrad/s.
struct Ground {
  int left=0,right=0;
  uint32_t begin=0,beat=0,last=0,lastL=0,lastR=0;
  int prevL=0,prevR=0;
  double yaw=0;
  bool used=false,turn=false;
  bool arm(const char *s,unsigned n,uint32_t now) {
    if(used) return false;
    if(n==5 && !memcmp(s,"F 060",5)) {
      turn=false;left=right=1;
    } else if(n==7 && (!memcmp(s,"Y L 100",7) || !memcmp(s,"Y R 100",7))) {
      turn=true;right=s[2]=='L'?1:-1;left=-right;
    } else return false;
    begin=beat=last=lastL=lastR=now;used=true;return true;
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
