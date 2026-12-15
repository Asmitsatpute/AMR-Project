#include "firmware/AmrGround/Ground.h"
#include <cassert>
#include <initializer_list>
#include <cstdio>
int main(){
 Ground g;
 for(auto s:{"V 100 100","G X 15 15","G F 26 10","G L 51 35","G R 40 41","G R 40 34","G F 15 09","G F 15 15x"}) assert(!g.arm(s,strlen(s),0));
 for(auto mode:{"G F 15 14","G L 40 39","G R 40 39"}){
  g=Ground{};uint32_t t=0xffffff00;assert(g.arm(mode,9,t));assert(!g.arm(mode,9,t));
  for(int i=0;i<3000;i+=20){g.beat=t+i;assert(!g.check(t+i,g.left*(i/140),g.right*(i/140),mode[2]=='F'?0:g.right*.08,true));assert(g.pwm(t+i)==(i<1000?g.start:g.hold));}
  assert(!strcmp(g.check(t+3000,0,0,0,true),"TIME"));
 }
 auto init=[&](){g=Ground{};assert(g.arm("G L 40 40",9,0));};
 init();assert(!strcmp(g.check(180,0,0,0,true),"LINK"));
 init();assert(!strcmp(g.check(10,0,0,0,false),"IMU"));
 init();assert(!strcmp(g.check(10,0,0,1,true),"YAW"));
 init();assert(!strcmp(g.check(10,1,0,0,true),"SIGN"));
 init();assert(!strcmp(g.check(10,-6,0,0,true),"UNEVEN"));
 init();assert(!strcmp(g.check(10,-32,32,0,true),"TRAVEL"));
 init();for(int i=0;i<550;i+=50){g.beat=i;assert(!g.check(i,0,0,0,true));}assert(!strcmp(g.check(550,0,0,0,true),"STALL"));
 init();for(int i=0;i<900;i+=50){g.beat=i;assert(!g.check(i,-i/150,i/150,0,true));}assert(!strcmp(g.check(900,-6,6,0,true),"NO_TURN"));
 puts("PASS commands, holding PWM, rollover, time, link, IMU, yaw, direction, imbalance, travel, stall, no turn");
}
