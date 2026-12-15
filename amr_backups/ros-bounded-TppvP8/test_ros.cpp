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
    if(!s.active){assert(s.locked && !lp && !rp && !s.pid.left && !s.pid.right);break;}
    int prevL=s.pid.left,prevR=s.pid.right;
    if(n) assert(s.pid.update(s.limit,ms,rate,l,r,lt,rt,ms*1000));
    if(s.limit.turn) assert(s.pid.left==lp && s.pid.right==rp);
    else {
      assert(abs(s.pid.left-prevL)<=2 && abs(s.pid.right-prevR)<=2);
      if(ms>200) assert(s.pid.left>0 && s.pid.right>0);
    }
    n++;
  }
  assert(n>=100 && s.locked && !strcmp(s.state,!s.limit.turn?"TIME":s.limit.right==1?"UNEVEN":"TRAVEL"));
  printf("PASS %s replay, %d samples, stop %s\n",cmd,n,s.state);
}
int main(int argc,char **argv){
  if(argc==2){replay(argv[1]);return 0;}
  for(auto bad:{"V 1200 1200","N1 W 326 -326","N1 V 1201 1201","N1 V 1 700","N1 V -1 -1","N1 V 1 1x","N1 W 50 50"}){
    Session s;s.check(0,0,0,0,true,true);s.command(bad,0,0,0,0);assert(s.locked && !s.active);
  }
  const char *go="N1 V 1200 1200";
  Session s;s.command(go,0,0,0,0);assert(!s.active);
  s.check(0,0,0,0,true,true);s.command(go,0,0,0,0);assert(s.active);
  s.command("N1 V 875 1525",80,0,0,0);assert(s.pid.targetL==875 && s.pid.targetR==1525);
  s.command("N1 W -325 325",90,0,0,0);assert(s.locked && !s.active && !strcmp(s.state,"MODE"));
  for(auto fault:{"STOP","LINK","IMU","STALL"}){
    Session q;q.check(0,0,0,0,true,true);q.command("N1 W 325 -325",0,0,0,0);
    assert(q.active && q.pid.left==40 && q.pid.right==-40);
    if(!strcmp(fault,"STOP")) q.command("N1 V 0 0",10,0,0,0);
    if(!strcmp(fault,"LINK")) q.check(180,0,0,0,true,false);
    if(!strcmp(fault,"IMU")) q.check(10,0,0,0,false,false);
    if(!strcmp(fault,"STALL")) for(int i=50;i<=550;i+=50){q.check(i,0,0,0,true,false);q.command("N1 W 325 -325",i,0,0,0);}
    q.check(2000,0,0,0,true,true);q.command(go,2000,0,0,0);
    assert(!strcmp(q.state,fault) && q.locked && !q.active && !q.pid.left && !q.pid.right);
  }
  puts("PASS readiness, limits, changing targets, stop, mode, stale link, IMU, stall, lockout");
}
