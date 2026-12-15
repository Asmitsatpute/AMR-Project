#pragma once
#include <stdint.h>
#include <math.h>

// Host-testable actuator permission and bounded-command state machine.
namespace ros_base {
constexpr double WHEEL_RADIUS=.05,TRACK=.325,MAX_WHEEL=3.0;
constexpr uint32_t COMMAND_MS=500,ARM_IDLE_MS=5000,TURN_MS=15000;
// DRIVE has no fixed lifetime: fresh full wheel commands sustain motion.
// Navigation progress and mission deadlines belong to the ROS controller.
constexpr uint32_t CONTROL_MS=200,CONTROL_MAX_MS=300,IMU_MAX_MS=100;
constexpr double OVERSPEED=8.0; // Provisional commissioning cutoff, not a certified mechanical rating.
constexpr uint8_t LINEAR_MIN=25,LINEAR_MAX=40,TURN_MIN=50,TURN_MAX=65;
enum class State:uint8_t { BOOT,SELF_TEST,UNCALIBRATED,CALIBRATING,DISARMED,ARMED_IDLE,ACTIVE,FAULT };
enum class Mode:uint8_t { NONE,DRIVE,TURN,ANGLE };
enum class Fault:uint8_t { NONE,COMMAND_TIMEOUT,AGENT_LOST,INVALID_COMMAND,SESSION_MISMATCH,
 OWNER_CONFLICT,INVALID_CONFIG,ENCODER_MISSING,ENCODER_DIRECTION,ENCODER_JUMP,OVERSPEED,
 TRACKING_ERROR,IMU_NOT_FOUND,IMU_ID,IMU_READ,IMU_STALE,IMU_TIMING,IMU_MOUNT,
 CALIBRATION,CONTROL_DEADLINE,ACTION_DEADLINE,WATCHDOG_INIT,INTERNAL,WATCHDOG_RESET,
 HEADING_DIRECTION,HEADING_OVERSHOOT,TRANSPORT_TX };
struct Observation {
 uint32_t commandAge=0,sensorAge=0,sampleInterval=0;
 int32_t leftTicks=0,rightTicks=0;
 float leftSpeed=0,rightSpeed=0,ax=0,ay=0,az=0,gx=0,gy=0,gz=0;
 uint8_t leftPwm=0,rightPwm=0;
};
struct FirstFault {
 Fault code=Fault::NONE;uint16_t detail=0;State previous=State::BOOT;
 uint32_t timeMs=0,session=0,sequence=0;
 double leftTarget=0,rightTarget=0;
 Observation observation;
};
struct Gains {double kp=1,ki=2,kd=0,ff=20.7;};
struct Config {
 Gains left,right;
 Config(){right.ff=19.6;}
 bool valid()const{
  const Gains both[]={left,right};
  for(const auto &g:both)
   if(!isfinite(g.kp)||!isfinite(g.ki)||!isfinite(g.kd)||!isfinite(g.ff)||
      g.kp<0||g.kp>12||g.ki<0||g.ki>5||g.kd<0||g.kd>1||g.ff<0||g.ff>35)return false;
  return true;
 }
};
struct LinearPid {
 double integral=0,previous=0;bool seen=false;
 void reset(){integral=previous=0;seen=false;}
 uint8_t output(double target,double speed,const Gains &g,double dt){
  if(target<=0||!isfinite(target)||!isfinite(speed)||!isfinite(dt)||dt<=0){reset();return 0;}
  const double derivative=seen?(speed-previous)/dt:0;seen=true;previous=speed;
  const double error=target-speed;
  const double base=g.ff*target/3+g.kp*error-g.kd*derivative;
  const double candidate=integral+g.ki*error*dt;
  const double total=base+candidate;
  if((total>=LINEAR_MIN&&total<=LINEAR_MAX)||(total>LINEAR_MAX&&error<0)||(total<LINEAR_MIN&&error>0))
   integral=fmax(-35.,fmin(35.,candidate));
  return (uint8_t)(fmax((double)LINEAR_MIN,fmin((double)LINEAR_MAX,base+integral))+.5);
 }
};
struct Safety {
 State state=State::BOOT;
 Mode mode=Mode::NONE;
 Fault fault=Fault::NONE;
 FirstFault first;
 Observation observation;
 Config config;
 bool connected=false,calibrated=false,healthy=false,stationary=false;
 bool armLow=false,zeroSeen=false;
 uint32_t token=0,session=0,sequence=0,armedAt=0,actionAt=0,lastCommand=0;
 uint32_t rejected=0;
 double leftTarget=0,rightTarget=0;
 bool armed()const{return state==State::ARMED_IDLE||state==State::ACTIVE;}
 bool active()const{return state==State::ACTIVE;}
 void stop(){
  leftTarget=rightTarget=0;mode=Mode::NONE;armLow=zeroSeen=false;
  if(fault!=Fault::NONE)state=State::FAULT;
  else state=calibrated?State::DISARMED:State::UNCALIBRATED;
 }
 void trip(Fault code,uint32_t now,uint16_t detail=0){
  if(fault==Fault::NONE){
   first.code=code;first.detail=detail;first.timeMs=now;first.previous=state;
   first.session=session;first.sequence=sequence;first.leftTarget=leftTarget;first.rightTarget=rightTarget;
   first.observation=observation;fault=code;
  }
  stop();
 }
 void connection(bool present,uint32_t newToken,uint32_t now){
  if(!present&&armed())trip(Fault::AGENT_LOST,now);
  connected=present;token=newToken;session=sequence=0;stop();
 }
 bool hello(uint32_t bootToken,uint32_t owner,uint32_t now){
  if(armed()){trip(Fault::OWNER_CONFLICT,now);return false;}
  if(!connected||bootToken!=token||owner==0){++rejected;return false;}
  if(session!=0&&session!=owner){++rejected;return false;}
  session=owner;return true; // Same-owner HELLO cannot rewind sequence.
 }
 bool envelope(uint32_t bootToken,uint32_t owner,uint32_t seq){
  if(!connected||bootToken!=token||owner==0||owner!=session||seq==0||seq<=sequence){++rejected;return false;}
  sequence=seq;return true;
 }
 bool clear(uint32_t now){
  if(armed()||!healthy||!stationary)return false;
  // WDT initialization/internal failures require reset/review, not a host bypass.
  if(fault==Fault::WATCHDOG_INIT||fault==Fault::INTERNAL)return false;
  (void)now;fault=Fault::NONE;stop();return true; // First snapshot retained for diagnosis.
 }
 bool arm(bool request,uint32_t now){
  if(!request){stop();armLow=true;return true;}
  if(!armLow||!connected||!session||!healthy||!calibrated||!stationary||fault!=Fault::NONE||armed())return false;
  armLow=false;zeroSeen=false;state=State::ARMED_IDLE;mode=Mode::NONE;
  armedAt=lastCommand=now;leftTarget=rightTarget=0;return true;
 }
 bool zero(uint32_t now){
  tick(now); // Permission expiry wins even when a queued ZERO arrives at its boundary.
  // A late authenticated ZERO is harmless after stop/idle expiry. Do not
  // renew command time, restore permission, satisfy a handshake or clear faults.
  if(state==State::DISARMED&&fault==Fault::NONE)return true;
  if(state!=State::ARMED_IDLE)return false;
  zeroSeen=true;lastCommand=now;return true;
 }
 bool beginMode(Mode requested,uint32_t now){
  if(!armed()||!zeroSeen||!healthy||!calibrated||fault!=Fault::NONE)return false;
  if(active())return mode==requested;
  if(!stationary)return false;
  mode=requested;state=State::ACTIVE;actionAt=now;return true;
 }
 bool motion(Mode requested,double left,double right,uint32_t now){
  if(!isfinite(left)||!isfinite(right)||fabs(left)>MAX_WHEEL||fabs(right)>MAX_WHEEL)return false;
  if(requested==Mode::DRIVE){if(left<0||right<0)return false;}
  else if(requested==Mode::TURN){if(fabs(left+right)>1e-6)return false;}
  else return false;
  // Direction cannot change while active. Stop, settle and explicitly rearm first.
  if(active()&&((leftTarget*left<0)||(rightTarget*right<0)))return false;
  if(!beginMode(requested,now))return false;
  leftTarget=left;rightTarget=right;lastCommand=now;return true;
 }
 bool angle(uint32_t now){
  if(active()||!beginMode(Mode::ANGLE,now))return false;
  lastCommand=now;return true;
 }
 bool heartbeat(uint32_t now){
  // Heartbeat only sustains a bounded local angle action, never stale wheel targets.
  if(!active()||mode!=Mode::ANGLE)return false;
  lastCommand=now;return true;
 }
 void tick(uint32_t now){
  if(!armed())return;
  if(!connected){trip(Fault::AGENT_LOST,now);return;}
  if(!healthy||!calibrated){trip(Fault::IMU_STALE,now);return;}
  if(now-lastCommand>=COMMAND_MS){trip(Fault::COMMAND_TIMEOUT,now);return;}
  if(state==State::ARMED_IDLE&&now-armedAt>=ARM_IDLE_MS){stop();return;}
  if(active()&&mode!=Mode::DRIVE&&now-actionAt>=TURN_MS)trip(Fault::ACTION_DEADLINE,now);
 }
};
}
