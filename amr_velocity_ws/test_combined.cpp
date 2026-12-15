#include "firmware/AmrCombined/Combined.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>

// Replay the measured gyro and tick sequence, including the terminating trip.
void replay(const char *cmd) {
  Ground g; Combined pid; EncoderTiming empty{};
  assert(g.arm(cmd,7,0));
  int ms,l,r,gz,lp,rp,n=0;
  const char *trip=nullptr;
  while(scanf("%d%d%d%d%d%d",&ms,&l,&r,&gz,&lp,&rp)==6) {
    assert(!trip);
    double rate=gz*.001;
    if(!n) pid.start(g,0,rate);
    else {
      g.beat=ms;
      trip=g.check(ms,l,r,rate,true);
      if(trip){assert(!lp && !rp);break;}
      assert(pid.update(g,ms,rate,l,r,empty,empty,ms*1000));
    }
    assert(pid.left==lp && pid.right==rp);n++;
  }
  assert(n>=100 && trip && !strcmp(trip,g.right==1?"UNEVEN":"TRAVEL"));
  printf("%s: matched %d active samples and %s stop\n",cmd,n,trip);
}
// Logs contain counts, not ISR timestamps. Approximate edges at sample time.
void forwardReplay(){
  Ground g;Combined pid;EncoderTiming lt{},rt{};
  assert(g.arm("F 060",5,0));pid.start(g,0,0);
  int ms,l,r,gz,lp,rp,dl=0,dr=0,oldCuts=0,newCuts=0,oldL=0,oldR=0,peak=0;
  bool finished=false;
  while(scanf("%d%d%d%d%d%d",&ms,&l,&r,&gz,&lp,&rp)==6){
    if(!ms) continue;
    g.beat=ms;
    const char *trip=g.check(ms,l,r,gz*.001,true);
    if(trip){assert(!strcmp(trip,"TIME") && !lp && !rp);finished=true;break;}
    if(l!=dl) recordEncoderEdge(lt,ms*1000,1);
    if(r!=dr) recordEncoderEdge(rt,ms*1000,1);
    dl=l;dr=r;
    int prevL=pid.left,prevR=pid.right;
    assert(pid.update(g,ms,gz*.001,l,r,lt,rt,ms*1000));
    assert(abs(pid.left-prevL)<=2 && abs(pid.right-prevR)<=2);
    assert(pid.left>=0 && pid.left<=20 && pid.right>=0 && pid.right<=20);
    oldCuts+=(oldL && !lp)+(oldR && !rp);
    newCuts+=(prevL && !pid.left)+(prevR && !pid.right);
    oldL=lp;oldR=rp;
    if(pid.left>peak) peak=pid.left;
    if(pid.right>peak) peak=pid.right;
  }
  assert(finished && oldCuts>90 && newCuts==0 && peak>=15);
  printf("Approximate forward replay: drive-to-zero transitions %d -> %d across both sides, peak %d\n",oldCuts,newCuts,peak);
}
int main(int argc,char **argv){
  if(argc==2){if(!strcmp(argv[1],"F 060")) forwardReplay();else replay(argv[1]);return 0;}
  WheelPID w;
  for(int i=1;i<=20;i++) assert(w.step(1200,0,false,.02,false)==(i<8?2*i:15));
  assert(w.step(0,0,false,.02,false)==0 && !w.duty);
  assert(w.step(1200,NAN,false,.02,true)==0);
  Ground g; Combined pid; EncoderTiming lt{},rt{};
  for(auto cmd:{"V 1200 1200","W -325 325","F 061","F 060x","F -60","Y L 101"})
    assert(!g.arm(cmd,strlen(cmd),0));
  for(int pass=0;pass<2;pass++){
    g=Ground{};assert(g.arm("F 060",5,0));pid.start(g,0,0);
    assert(!pid.left && !pid.right && !g.turn && !g.arm("Y R 100",7,0));
    lt=rt=EncoderTiming{};int l=0,r=0,sumL=0,sumR=0;
    for(int ms=20;ms<=1200;ms+=20){
      if(ms%60==0){recordEncoderEdge(lt,ms*1000,1);++l;}
      if(ms%80==0){recordEncoderEdge(rt,ms*1000,1);++r;}
      g.beat=ms;assert(!g.check(ms,l,r,0,true));
      assert(pid.update(g,ms,0,l,r,lt,rt,ms*1000));
      assert(pid.left>=0 && pid.left<=45 && pid.right>=0 && pid.right<=45);
      sumL+=pid.left;sumR+=pid.right;
    }
    assert(sumL>0 && sumR>sumL);
    assert(!strcmp(g.check(1220,l+1,r,0,true),"UNEVEN"));
    g=Ground{};assert(g.arm("Y R 100",7,0));pid.start(g,0,0);
    assert(pid.left==40 && pid.right==-40 && !g.arm("F 060",5,0));
    assert(!pid.update(g,56,0,0,0,lt,rt,56000) && !pid.left && !pid.right);
  }
  auto reset=[&](){g=Ground{};assert(g.arm("F 060",5,0));};
  reset();assert(!strcmp(g.check(20,0,0,.36,true),"YAW"));
  reset();assert(!strcmp(g.check(20,0,0,0,false),"IMU"));
  reset();assert(!strcmp(g.check(20,-1,0,0,true),"SIGN"));
  reset();assert(!strcmp(g.check(20,55,55,0,true),"TRAVEL"));
  reset();assert(!strcmp(g.check(180,0,0,0,true),"LINK"));
  reset();assert(!strcmp(g.check(3000,0,0,0,true),"TIME"));
  reset();for(int i=0;i<550;i+=50){g.beat=i;assert(!g.check(i,0,0,0,true));}
  assert(!strcmp(g.check(550,0,0,0,true),"STALL"));
  puts("PASS independent wheels, bounded commands, mode reset, fault and stop checks");
}
