#pragma once
#include <stdint.h>
#include <math.h>
#include <string.h>

// Monitor recent motion, not total mission distance. Samples span 450-500 ms.
struct Ground {
  struct Sample { int l=0,r=0; double yaw=0,requested=0,extraL=0,extraR=0; } history[10];
  int left=0,right=0,prevL=0,prevR=0,lead=0;
  int recentL=0,recentR=0,expectedMilliTicks=0;
  unsigned index=0;
  uint32_t beat=0,last=0,lastL=0,lastR=0,sampled=0,progress=0;
  double yaw=0,requested=0,progressYaw=0,extraL=0,extraR=0;
  bool turn=false;
  void arm(int direction,uint32_t now) {
    *this=Ground{};
    turn=direction!=0;right=turn?direction:1;left=turn?-direction:1;
    sampled=progress=beat=last=lastL=lastR=now;
  }
  const char *check(uint32_t now,int dl,int dr,double rate,bool fresh,int targetL,int targetR) {
    if(now-beat>=180) return "LINK";
    if(!fresh || !isfinite(rate) || now-last>60) return "IMU";
    double dt=(now-last)*.001;
    yaw+=rate*dt;
    requested+=(targetR-targetL)*dt/6500.;
    last=now;
    int l=dl*left,r=dr*right;
    if(l<prevL || r<prevR) return "SIGN";
    if(l!=prevL) lastL=now;
    if(r!=prevR) lastR=now;
    prevL=l;prevR=r;
    if(now-lastL>=550 || now-lastR>=550) return "STALL";
    const Sample &old=history[index];
    const int nl=l-old.l,nr=r-old.r;
    const double angle=yaw-old.yaw,expected=requested-old.requested;
    if(fabs(rate)>(turn?.85:.35) || fabs(angle)>(turn?.35:.10)) return "YAW";
    if(turn && angle*right<-.035) return "REVERSE";
    // Account only for extra ticks requested above 80 mm/s in this window.
    // A speed change must not retroactively change the whole window's limit.
    const double tickScale=dt*96/(2000*3.141592654);
    extraL+=fmax(0.,targetL-1600)*tickScale;
    extraR+=fmax(0.,targetR-1600)*tickScale;
    if(nl>=17+extraL-old.extraL || nr>=17+extraR-old.extraR) return "OVERSPEED";
    // Allow intentional differential travel on forward curves, not on spins.
    lead=nl-nr;
    recentL=nl;recentR=nr;
    const double expectedLead=turn?0:-expected*.325*96/(.1*3.141592654);
    expectedMilliTicks=lround(expectedLead*1000);
    if(fabs(lead-expectedLead)>5.) return "UNEVEN";
    if(turn && now-progress>=900) {
      if((yaw-progressYaw)*right<.015) return "NO_TURN";
      progress=now;progressYaw=yaw;
    }
    if(now-sampled>=50) {
      history[index]={l,r,yaw,requested,extraL,extraR};
      index=(index+1)%10;sampled+=50;
    }
    return nullptr;
  }
};
