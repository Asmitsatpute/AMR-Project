#pragma once
#include <stdint.h>
#include <math.h>
#include <string.h>

// One bounded turn per explicit arm. Only a 0.100 rad/s target is enabled.
struct Ground {
  int left=0,right=0;
  uint32_t begin=0,beat=0,last=0,lastL=0,lastR=0;
  int prevL=0,prevR=0;
  double yaw=0;
  bool used=false;
  bool arm(const char *s,unsigned n,uint32_t now) {
    if(used || n!=7 || (memcmp(s,"Y L 100",7) && memcmp(s,"Y R 100",7))) return false;
    right=s[2]=='L'?1:-1;left=-right;
    begin=beat=last=lastL=lastR=now;used=true;return true;
  }
  const char *check(uint32_t now,int dl,int dr,double rate,bool fresh) {
    if(now-begin>=3000) return "TIME";
    if(now-beat>=180) return "LINK";
    if(!fresh || !isfinite(rate) || now-last>60) return "IMU";
    yaw+=rate*(now-last)*.001;last=now;
    if(fabs(rate)>0.85 || fabs(yaw)>.35) return "YAW";
    if(yaw*right<-.035) return "REVERSE";
    int l=dl*left,r=dr*right;
    if(l<prevL || r<prevR) return "SIGN";
    if(l>=32 || r>=32) return "TRAVEL";
    if(l-r>5 || r-l>5) return "UNEVEN";
    if(l!=prevL) lastL=now;
    if(r!=prevR) lastR=now;
    prevL=l;prevR=r;
    if(now-lastL>=550 || now-lastR>=550) return "STALL";
    if(now-begin>=900 && fabs(yaw)<.015) return "NO_TURN";
    return nullptr;
  }
};
