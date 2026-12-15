#include "../BaseSafety.h"
#include "../BaseProtocol.h"
#include <cassert>
#include <cstring>
#include <cstdio>
using namespace ros_base;
static void ready(Safety &s,uint32_t now=100){
 s.connection(true,123,now);s.calibrated=s.healthy=s.stationary=true;s.stop();
 assert(s.hello(123,456,now));assert(s.envelope(123,456,1));
 assert(s.arm(false,now));assert(s.arm(true,now));assert(s.zero(now));
}
int main(){
 Safety s;assert(!s.armed());assert(!s.arm(true,0));assert(!s.motion(Mode::DRIVE,3,3,0));
 ready(s);assert(s.state==State::ARMED_IDLE);assert(s.motion(Mode::DRIVE,3,2,101));
 assert(s.active());const uint32_t start=s.actionAt;
 assert(!s.heartbeat(102));assert(!s.motion(Mode::TURN,1,-1,102));
 // Continuous fresh DRIVE commands survive the former20s cap, including60s.
 for(uint32_t t=200;t<=60100;t+=100){assert(s.motion(Mode::DRIVE,3,2,t));s.tick(t);assert(s.active());}
 assert(s.actionAt==start);s.tick(60599);assert(s.active());
 s.tick(60600);assert(!s.armed()&&s.fault==Fault::COMMAND_TIMEOUT);
 assert(s.leftTarget==0&&s.rightTarget==0);assert(!s.arm(true,60601));
 assert(s.clear(60602));assert(!s.arm(true,60603));
 assert(s.arm(false,60603));assert(s.arm(true,60603));assert(!s.motion(Mode::DRIVE,1,1,60604));
 Safety bounded;ready(bounded);assert(bounded.motion(Mode::TURN,1,-1,100));
 for(uint32_t t=200;t<15100;t+=100){assert(bounded.motion(Mode::TURN,1,-1,t));bounded.tick(t);assert(bounded.active());}
 assert(bounded.motion(Mode::TURN,1,-1,15100));bounded.tick(15100);
 assert(bounded.fault==Fault::ACTION_DEADLINE&&!bounded.armed());
 Safety boundedAngle;ready(boundedAngle);assert(boundedAngle.angle(100));
 for(uint32_t t=200;t<15100;t+=100){assert(boundedAngle.heartbeat(t));boundedAngle.tick(t);assert(boundedAngle.active());}
 assert(boundedAngle.heartbeat(15100));boundedAngle.tick(15100);
 assert(boundedAngle.fault==Fault::ACTION_DEADLINE&&!boundedAngle.armed());
 s.stop();ready(s);assert(s.motion(Mode::DRIVE,3,0,101));s.tick(601);
 assert(s.fault==Fault::COMMAND_TIMEOUT&&!s.armed());
 const auto first=s.first;s.trip(Fault::INTERNAL,700,77);assert(s.first.code==first.code&&s.first.timeMs==first.timeMs);
 assert(!s.envelope(123,456,1));assert(s.lastCommand==101);
 assert(!s.envelope(124,456,2));assert(!s.envelope(123,457,2));assert(s.envelope(123,456,2));
 assert(s.hello(123,456,701));assert(s.sequence==2);assert(!s.hello(123,999,701));
 Safety turn;ready(turn);assert(turn.motion(Mode::TURN,1,-1,101));
 assert(!turn.motion(Mode::TURN,-1,1,102));assert(!turn.motion(Mode::TURN,1,1,102));
 turn.connection(false,124,103);assert(!turn.armed()&&turn.fault==Fault::AGENT_LOST);
 turn.connection(true,125,104);assert(turn.session==0&&!turn.arm(true,104));
 Safety conflict;ready(conflict);assert(!conflict.hello(123,789,102));assert(conflict.fault==Fault::OWNER_CONFLICT);
 Safety invalid;ready(invalid);assert(!invalid.motion(Mode::DRIVE,NAN,0,101));assert(!invalid.motion(Mode::DRIVE,-1,0,101));
 assert(!invalid.motion(Mode::DRIVE,3.01,0,101));invalid.calibrated=false;invalid.tick(102);assert(!invalid.armed());
 Safety angle;ready(angle);assert(angle.angle(101));assert(!angle.angle(102));assert(angle.heartbeat(201));
 assert(angle.actionAt==101);angle.tick(701);assert(angle.fault==Fault::COMMAND_TIMEOUT);
 Safety clear;clear.fault=Fault::WATCHDOG_INIT;clear.healthy=clear.stationary=true;assert(!clear.clear(1));
 Safety wrap;ready(wrap,0xffffff00u);assert(wrap.motion(Mode::DRIVE,1,1,0xffffff01u));
 wrap.tick((uint32_t)(0xffffff01u+500u));assert(wrap.fault==Fault::COMMAND_TIMEOUT);
 // Late ZERO is idempotent only when already fault-free/disarmed.
 Safety idle;ready(idle);const uint32_t idleAt=idle.armedAt;
 for(uint32_t t=200;t<5100;t+=100){assert(idle.zero(t));assert(idle.state==State::ARMED_IDLE);}
 const uint32_t previousCommand=idle.lastCommand;
 assert(idle.zero(5100));assert(idle.state==State::DISARMED&&idle.fault==Fault::NONE);
 assert(idle.armedAt==idleAt&&idle.lastCommand==previousCommand&&!idle.armLow&&!idle.zeroSeen);
 assert(idle.zero(5200));assert(!idle.arm(true,5201));
 assert(!idle.motion(Mode::DRIVE,1,1,5202));
 assert(idle.arm(false,5203));assert(idle.zero(5204));
 assert(!idle.zeroSeen&&idle.armLow); // A pre-arm zero cannot satisfy post-arm handshake.
 assert(idle.arm(true,5205));assert(!idle.motion(Mode::DRIVE,1,1,5206));assert(idle.zero(5207));
 Safety faulted;ready(faulted);faulted.trip(Fault::IMU_MOUNT,101);
 assert(!faulted.zero(102)&&faulted.fault==Fault::IMU_MOUNT&&!faulted.armed());
 Safety expiredCommand;ready(expiredCommand);assert(!expiredCommand.zero(600));
 assert(expiredCommand.fault==Fault::COMMAND_TIMEOUT); // Late ZERO cannot hide real command loss.
 Safety wrapIdle;ready(wrapIdle,0xfffff000u);
 for(uint32_t dt=100;dt<5000;dt+=100)assert(wrapIdle.zero((uint32_t)(0xfffff000u+dt)));
 assert(wrapIdle.zero((uint32_t)(0xfffff000u+5000u))&&wrapIdle.state==State::DISARMED);

 LinearPid pid;Gains g;assert(pid.output(0,0,g,.2)==0);
 assert(LINEAR_MIN==25&&LINEAR_MAX==40&&TURN_MIN==50&&TURN_MAX==65);
 assert(pid.output(.01,100,g,.2)==25); // Requested minimum applies only to nonzero targets.
 assert(pid.output(3,0,g,.2)>=25&&pid.output(3,0,g,.2)<=40);
 for(int i=0;i<100;++i)assert(pid.output(3,0,g,.2)<=40);
 assert(pid.output(3,-100,g,.2)==40); // Saturation remains bounded.
 pid.output(0,0,g,.2);assert(pid.integral==0);assert(pid.output(1,NAN,g,.2)==0);
 Config config;assert(config.valid());config.left.ff=36;assert(!config.valid());
 Command c;char good[]="V1 123 456 3 WHEELS 1 1.4 -1.4";
 assert(parse(good,c)&&c.count==3&&c.values[2]==-1.4&&c.sequence==3);
 char stop[]="STOP";assert(parse(stop,c)&&c.stop);
 char hello[]="V1 123 456 0 HELLO";assert(parse(hello,c)&&c.hello);
 const char *bad[]={"", "V1 123 456 1 WHEELS 0 nan 0", "V1 -1 456 1 ZERO",
  "V1 4294967296 456 1 ZERO", "V1 123 456 1 HELLO", "V1 123 456 1 CONFIG 1 2 3 4 5 6 7 8 9"};
 for(auto text:bad){char buffer[200];strcpy(buffer,text);assert(!parse(buffer,c));}
 uint32_t number;assert(unsignedWord("4294967295",number)&&number==UINT32_MAX);
 puts("PASS: default disabled, arm/zero/session/replay, bounded actions, no reversal, first fault, disconnect, heartbeat, timer wrap, PID limits, strict protocol");
}
