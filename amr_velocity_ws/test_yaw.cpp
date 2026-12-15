#include "firmware/AmrYaw/YawPID.h"
#include "firmware/AmrYaw/Ground.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include <cstdlib>

void guards(){
  Ground g;
  for(auto s:{"G L 45 45","B L 40 40","Y F 100","Y L 101","Y R 100x","Y L 10"})
    assert(!g.arm(s,strlen(s),0));
  auto init=[&](){g=Ground{};assert(g.arm("Y L 100",7,0));assert(!g.arm("Y R 100",7,0));};
  init();assert(!strcmp(g.check(180,0,0,0,true),"LINK"));
  init();assert(!strcmp(g.check(20,0,0,0,false),"IMU"));
  init();assert(!strcmp(g.check(20,0,0,.9,true),"YAW"));
  init();assert(!strcmp(g.check(20,1,0,0,true),"SIGN"));
  init();assert(!strcmp(g.check(20,-6,0,0,true),"UNEVEN"));
  init();assert(!strcmp(g.check(20,-32,32,0,true),"TRAVEL"));
  init();assert(!strcmp(g.check(3000,0,0,0,true),"TIME"));
  init();for(int i=0;i<550;i+=50){g.beat=i;assert(!g.check(i,0,0,0,true));}assert(!strcmp(g.check(550,0,0,0,true),"STALL"));
  init();for(int i=0;i<900;i+=50){g.beat=i;assert(!g.check(i,-i/150,i/150,0,true));}assert(!strcmp(g.check(900,-6,6,0,true),"NO_TURN"));
  init();g.yaw=-.034;assert(!strcmp(g.check(20,0,0,-.1,true),"REVERSE"));
  init();g.yaw=.349;assert(!strcmp(g.check(20,0,0,.1,true),"YAW"));
}
int main(int argc,char**){
  guards();
  for(int d:{-1,1}){
    YawPID p;uint32_t t=0xffffff00u;p.start(t,d,0);
    for(int i=1;i<=150;i++){
      assert(p.update(t+20*i,d,d*.04,d*4));
      assert(-d*p.left>=40 && -d*p.left<=45 && d*p.right>=40 && d*p.right<=45);
      if(i==1) assert(d>0 ? abs(p.right)>abs(p.left) : abs(p.left)>abs(p.right));
    }
    assert(!p.update(t+3100,d,0,0) && !p.left && !p.right);
    p.start(0,d,d*.15);assert(p.update(20,d,d*.15,3));
    assert(abs(p.left)<abs(p.right) && abs(p.right)<40);
    assert(!p.update(40,d,NAN,0) && !p.left && !p.right);
    // Illustrative first-order plants, not a calibrated physical model.
    for(double gain:{.012,.022,.035}){
      double rate=0,peak=0;p.start(0,d,0);
      for(int i=1;i<=149;i++){
        double effort=(abs(p.left)+abs(p.right))*.5;
        rate+=(fmax(0.,.1+gain*(effort-40)-(i>=45?.04:0))-rate)*.14;
        peak=fmax(peak,rate);assert(p.update(i*20,d,d*rate,0));
      }
      printf("dir %d gain %.3f final %.4f peak %.4f\n",d,gain,rate,peak);
      assert(fabs(rate-.10)<.03 && peak<.16);
    }
  }
  if(argc>1){
    YawPID p;int ms,l,r,g,lp,rp,n=0;double sum=0,old=0;
    while(scanf("%d%d%d%d%d%d",&ms,&l,&r,&g,&lp,&rp)==6){
      if(!ms){p.start(0,1,g*.001);continue;}
      if(!lp && !rp) break;
      assert(p.update(ms,1,g*.001,-l-r));
      if(ms>=2000){sum+=abs(p.left);old+=abs(lp);n++;}
    }
    assert(n>40 && sum>old && sum<=45*n);
    printf("Recorded CCW final second, mean left PWM magnitude: original %.2f, replay request %.2f (not physical)\n",old/n,sum/n);
  }
  puts("PASS gyro controller and trip checks");
}
