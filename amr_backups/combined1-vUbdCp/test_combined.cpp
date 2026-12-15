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
int main(int argc,char **argv){
  if(argc==2){replay(argv[1]);return 0;}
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
