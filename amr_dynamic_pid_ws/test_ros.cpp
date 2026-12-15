#include "firmware/AmrRos/Session.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>

void replay(const char *cmd){
  Session s; EncoderTiming lt{},rt{};
  int ms,l,r,gz,lp,rp,n=0,oldL=0,oldR=0;
  while(scanf("%d%d%d%d%d%d",&ms,&l,&r,&gz,&lp,&rp)==6){
    double rate=gz*.001;
    if(l!=oldL) recordEncoderEdge(lt,ms*1000,l>oldL?1:-1);
    if(r!=oldR) recordEncoderEdge(rt,ms*1000,r>oldR?1:-1);
    oldL=l;oldR=r;
    s.check(ms,l,r,rate,true,!ms);
    if(!n || !(n%4)) s.command(cmd,ms,l,r,rate);
    if(!lp && !rp && ms>0){s.command("N1 V 0 0",ms,l,r,rate);break;}
    if(!s.active){assert(s.locked && !s.pid.left && !s.pid.right);break;}
    int prevL=s.pid.left,prevR=s.pid.right;
    if(n) assert(s.pid.update(s.limit,ms,rate,l,r,lt,rt,ms*1000));
    if(s.limit.turn) {
      assert(abs(s.pid.left)<=45 && abs(s.pid.right)<=45);
      assert(s.pid.left*s.limit.left>=0 && s.pid.right*s.limit.right>=0);
    }
    else {
      assert(abs(s.pid.left-prevL)<=2 && abs(s.pid.right-prevR)<=2);
      if(ms>200) assert(s.pid.left>0 && s.pid.right>0);
    }
    n++;
  }
  assert(!s.active && !s.pid.left && !s.pid.right);
  // Recorded clockwise skid: right advanced 12 ticks vs 6 left over the
  // recent window. The dynamic imbalance guard must stop this trace.
  if(s.limit.turn && s.limit.right<0)
    assert(n>=80 && s.locked && !strcmp(s.state,"UNEVEN"));
  else assert(n>=100 && !s.locked);
  printf("PASS %s replay, %d samples, stop %s\n",cmd,n,s.state);
}
int main(int argc,char **argv){
  if(argc==2){replay(argv[1]);return 0;}
  for(auto bad:{"V 1200 1200","N1 W 651 -651","N1 V 2401 2401","N1 V 1 1302","N1 V 3001 1799","N1 V -1 -1","N1 V 1 1x","N1 W 50 50"}){
    Session s;s.check(0,0,0,0,true,true);s.command(bad,0,0,0,0);assert(s.locked && !s.active);
  }
  for(auto cmd:{"N1 W 650 -650","N1 W -650 650"}){
    Session turn;turn.check(0,0,0,0,true,true);turn.command(cmd,0,0,0,0);
    assert(turn.active && abs(turn.pid.left)==40 && abs(turn.pid.right)==40);
    assert(fabs(turn.pid.yaw.target-.2)<1e-6);
  }
  Session cruise;cruise.check(0,0,0,0,true,true);
  for(int t=0;t<=15000;t+=20){
    int count=int(t*.12*96/(100*M_PI));
    cruise.check(t,count,count,0,true,true);
    if(t%80==0) cruise.command("N1 V 2400 2400",t,count,count,0);
    assert(cruise.active && !cruise.locked);
  }
  cruise.check(15010,600,600,0,true,false);
  assert(cruise.locked && !strcmp(cruise.state,"OVERSPEED"));
  Session faster;faster.check(0,0,0,0,true,true);
  faster.command("N1 V 1600 1600",0,0,0,0);
  assert(faster.active && faster.pid.targetL==1600);
  faster.check(20,6,0,0,true,false);
  assert(faster.locked && faster.faultL==1600 && faster.limit.recentL==6 && !faster.pid.targetL);
  const char *go="N1 V 1200 1200";
  Session s;s.command(go,0,0,0,0);assert(!s.active);
  s.check(0,0,0,0,true,true);s.command(go,0,0,0,0);assert(s.active);
  s.command("N1 V 875 1525",80,0,0,0);assert(s.pid.targetL==875 && s.pid.targetR==1525);
  s.command("N1 W -325 325",90,0,0,0);assert(!s.locked && !s.active && !strcmp(s.state,"WAIT"));
  s.check(100,0,0,0,true,true);s.command(go,100,0,0,0);assert(!s.active);
  s.check(400,0,0,0,true,true);s.command(go,400,0,0,0);assert(s.active);
  for(int t=20;t<=20000;t+=20) {
    s.check(400+t,t/55,t/55,0,true,false);
    if(t%80==0) s.command(go,400+t,t/55,t/55,0);
    assert(s.active && !s.locked);
  }
  s.command("N1 V 0 0",20401,363,363,0);assert(!s.active && !s.locked);
  s.check(21000,363,363,0,true,true);s.command("N1 W -325 325",21000,363,363,0);
  for(int t=20;t<=20000;t+=20) {
    s.check(21000+t,363-t/100,363+t/100,.1,true,false);
    if(t%80==0) s.command("N1 W -325 325",21000+t,363-t/100,363+t/100,.1);
    assert(s.active && !s.locked);
  }
  s.check(41010,146,580,.1,true,false);assert(s.locked && !strcmp(s.state,"OVERSPEED"));
  for(auto fault:{"UNEVEN","LINK","IMU","STALL"}){
    Session q;q.check(0,0,0,0,true,true);q.command("N1 W 325 -325",0,0,0,0);
    assert(q.active && q.pid.left==40 && q.pid.right==-40);
    if(!strcmp(fault,"UNEVEN")) q.check(10,6,0,0,true,false);
    if(!strcmp(fault,"LINK")) q.check(180,0,0,0,true,false);
    if(!strcmp(fault,"IMU")) q.check(10,0,0,0,false,false);
    if(!strcmp(fault,"STALL")) for(int i=50;i<=550;i+=50){q.check(i,0,0,0,true,false);q.command("N1 W 325 -325",i,0,0,0);}
    q.check(2000,0,0,0,true,true);q.command(go,2000,0,0,0);
    assert(!strcmp(q.state,fault) && q.locked && !q.active && !q.pid.left && !q.pid.right);
  }
  puts("PASS readiness, limits, changing targets, stop, mode, stale link, IMU, stall, lockout");
}
