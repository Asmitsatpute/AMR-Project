#pragma once
#include <stdint.h>
#include <math.h>
#include <string.h>

// One run only per reset. Optional lower holding PWM after 1 s.
struct Ground {
  int left=0,right=0,start=0,hold=0;
  uint32_t begin=0,beat=0,last=0,lastL=0,lastR=0;
  int prevL=0,prevR=0;
  double yaw=0;
  bool used=false,balanced=false;
  // Diagnostic turns only. Reduce the leading side, never boost the lagging
  // side. Leave a tick of deadband for quantization and keep all trip limits.
  int output(int side,int lead,uint32_t now) const {
    int trim=balanced && lead>1 ? 2*(lead-1) : 0;
    if(trim>5) trim=5;
    return side*(pwm(now)-trim);
  }
  bool arm(const char *s,unsigned n,uint32_t now) {
    // G F 15 15, G L 40 39, or G R 40 40
    if(used || n!=9 || s[3]!=' ' || s[6]!=' ') return false;
    bool balance=!memcmp(s,"B L 40 40",9) || !memcmp(s,"B R 40 40",9);
    if(!balance && memcmp(s,"G ",2)) return false;
    if(s[2]!='F' && s[2]!='L' && s[2]!='R') return false;
    for(int i=4;i<9;i++) if(i!=6 && (s[i]<'0'||s[i]>'9')) return false;
    int a=10*(s[4]-'0')+s[5]-'0', b=10*(s[7]-'0')+s[8]-'0';
    if(a>(s[2]=='F'?25:50) || b>(a) || b<(s[2]=='F'?10:35)) return false;
    left=s[2]=='L'?-1:1;right=s[2]=='R'?-1:1;start=a;hold=b;
    balanced=balance;begin=beat=last=lastL=lastR=now;used=true;return true;
  }
  int pwm(uint32_t now) const {return now-begin<1000?start:hold;}
  const char *check(uint32_t now,int dl,int dr,double rate,bool fresh) {
    const bool turn=left!=right;
    if(now-begin>=3000) return "TIME";
    if(now-beat>=180) return "LINK";
    if(!fresh || !isfinite(rate) || now-last>60) return "IMU";
    yaw+=rate*(now-last)*.001;last=now;
    if(fabs(rate)>(turn?0.85:0.35) || fabs(yaw)>(turn?.35:.10)) return "YAW";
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
