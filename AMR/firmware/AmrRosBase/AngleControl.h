#pragma once
#include <math.h>
#include <stdint.h>
#include "Mpu6050.h"

// Standalone adaptation of AmrMicroRos/HeadingControl.h calibration/integration.
// Level sensor mounting: +X forward, +Y left, +Z up. No absolute/magnetic heading.
namespace angle_test {
constexpr double PI_VALUE=3.14159265358979323846;
constexpr double DEG=PI_VALUE/180.0;
constexpr double TOLERANCE=1*DEG;
constexpr double MOUNT_ACCEL_MAX_G=1.5; // Operator-selected relaxation, not accelerometer calibration.
constexpr uint32_t POWERED_LIMIT_MS=15000, DRY_LIMIT_MS=60000;
constexpr uint8_t PWM_MIN=50, RIGHT_TURN_PWM_MIN=50, PWM_MAX=65;

inline double wrap(double value){
  double result=fmod(value+PI_VALUE,2*PI_VALUE);
  if(result<0)result+=2*PI_VALUE;
  return result-PI_VALUE;
}
inline double shortest(double target,double current){
  const double result=wrap(target-current);
  // At exactly 180 degrees, consistently choose left/CCW.
  return fabs(result+PI_VALUE)<1e-10?PI_VALUE:result;
}
constexpr double LEFT_TURN_WHEEL_KP=6.0,RIGHT_TURN_WHEEL_KP=7.0;
inline uint8_t wheelPwm(double target,double measured,double kp=LEFT_TURN_WHEEL_KP,
                        uint8_t minimum=PWM_MIN){
  if(target==0)return 0;
  if(!isfinite(target)||!isfinite(measured)||!isfinite(kp)||kp<0||minimum>PWM_MAX)return 0;
  // Initial wheel-speed P only, not load-tuned. Saturation is intentional.
  double output=40.0+kp*(fabs(target)-fabs(measured));
  // Minimum is an output floor; retain the existing40-PWM baseline.
  if(output<minimum)output=minimum;
  if(output>PWM_MAX)output=PWM_MAX;
  return (uint8_t)(output+0.5);
}

struct Heading {
  enum State : uint8_t { UNCALIBRATED,CALIBRATING,READY,DRY,POWERED,COAST_DRY,COAST_POWERED,DONE,FAULT };
  enum Error : uint8_t { OK,IMU_STALE,BAD_TIMING,BAD_MOUNT,CAL_MOVED,NOT_READY,
    HEARTBEAT_LOST,DEADLINE,WRONG_DIRECTION,OVERSHOOT,EXTERNAL_STOP,ENCODER_FAULT };
  struct MountFault {
    bool valid=false;
    uint32_t sampleMs=0,sequence=0;
    uint8_t state=0,cause=0; // Bits:1 nonfinite magnitude,2 low g,4 high g,8 Z-up ratio.
    double ax=0,ay=0,az=0,gravity=0,zRatio=0,gx=0,gy=0,gz=0;
  } mountFault;
  State state=UNCALIBRATED;
  Error error=OK;
  bool calibrated=false,seen=false,dryVerified=false;
  double yaw=0,rate=0,bias=0,target=0,initialError=0,progress=0,previousRate=0;
  int8_t direction=1;
  uint32_t sampleMs=0,sequence=0,startMs=0,heartbeatMs=0,settleMs=0,count=0;
  double mean[3]={},m2[3]={};

  bool active()const{return state==DRY||state==POWERED||state==COAST_DRY||state==COAST_POWERED;}
  bool drive()const{return state==POWERED;}
  bool powered()const{return state==POWERED||state==COAST_POWERED;}
  bool settling()const{return state==COAST_DRY||state==COAST_POWERED;}
  bool fresh(uint32_t now)const{return calibrated&&seen&&now-sampleMs<=100;}
  double errorAngle()const{return shortest(target,yaw);}
  void abort(Error why,bool invalidate=false){
    state=FAULT;error=why;dryVerified=false;
    if(invalidate)calibrated=false;
  }
  void stop(){if(active()||state==CALIBRATING)abort(EXTERNAL_STOP);}
  void clear(){if(!active()&&state!=CALIBRATING){error=OK;state=calibrated?READY:UNCALIBRATED;}}
  bool calibrate(uint32_t now){
    if(active()||state==CALIBRATING)return false;
    calibrated=false;dryVerified=false;state=CALIBRATING;error=OK;
    mountFault=MountFault{};
    count=0;startMs=now;yaw=rate=previousRate=0;
    for(uint8_t i=0;i<3;++i){mean[i]=0;m2[i]=0;}
    return true;
  }
  bool begin(double degrees,bool power,uint32_t now){
    if(active()||state==CALIBRATING||state==FAULT||!fresh(now)||!isfinite(degrees)||fabs(rate)>0.05)
      return false;
    // User-requested: DRY completion is informational, not a powered-start gate.
    // The Arduino adapter still requires fresh calibration and explicit ARM.
    // Reduce degrees before converting to radians so any finite input remains bounded.
    target=wrap(fmod(degrees,360.0)*DEG);
    initialError=shortest(target,yaw);direction=initialError>=0?1:-1;
    progress=0;startMs=heartbeatMs=now;settleMs=0;error=OK;
    state=power?POWERED:DRY;
    if(fabs(initialError)<=TOLERANCE){state=power?COAST_POWERED:COAST_DRY;settleMs=now;}
    return true;
  }
  void heartbeat(uint32_t now){if(active())heartbeatMs=now;}
  void sample(const ImuReading &r,uint32_t stamp,uint32_t seq){
    if(seen&&seq==sequence)return;
    const bool reset=seen&&seq<sequence;
    const uint32_t dt=seen?stamp-sampleMs:0;
    seen=true;sampleMs=stamp;sequence=seq;
    if(reset){abort(BAD_TIMING,true);return;}
    const double g=sqrt(r.ax*r.ax+r.ay*r.ay+r.az*r.az);
    if(!isfinite(g)||g<0.8*9.80665||g>MOUNT_ACCEL_MAX_G*9.80665||r.az/g<0.94){
      // Freeze the first offending sample before invalidating calibration.
      // Snapshot uses the same configured predicate as the stop check; no filtering/debounce.
      if(!mountFault.valid){
        mountFault.valid=true;mountFault.sampleMs=stamp;mountFault.sequence=seq;
        mountFault.state=(uint8_t)state;
        mountFault.ax=r.ax;mountFault.ay=r.ay;mountFault.az=r.az;
        mountFault.gravity=g;mountFault.zRatio=isfinite(g)&&g>0?r.az/g:NAN;
        mountFault.gx=r.gx;mountFault.gy=r.gy;mountFault.gz=r.gz;
        if(!isfinite(g))mountFault.cause|=1;
        else{
          if(g<0.8*9.80665)mountFault.cause|=2;
          if(g>MOUNT_ACCEL_MAX_G*9.80665)mountFault.cause|=4;
          if(g>0&&r.az/g<0.94)mountFault.cause|=8;
        }
      }
      abort(BAD_MOUNT,true);return;
    }
    const double gyro[]={r.gx,r.gy,r.gz};
    for(double value:gyro)if(!isfinite(value)){abort(IMU_STALE,true);return;}
    if(state==CALIBRATING){
      if(count>0&&(dt==0||dt>100)){abort(BAD_TIMING,true);return;}
      for(double value:gyro)if(fabs(value)>0.15){abort(CAL_MOVED,true);return;}
      ++count;
      for(uint8_t i=0;i<3;++i){const double delta=gyro[i]-mean[i];mean[i]+=delta/count;m2[i]+=delta*(gyro[i]-mean[i]);}
      if(stamp-startMs>=3000){
        if(count<100){abort(CAL_MOVED,true);return;}
        for(uint8_t i=0;i<3;++i)if(m2[i]/(count-1)>0.02*0.02){abort(CAL_MOVED,true);return;}
        bias=mean[2];yaw=rate=previousRate=0;calibrated=true;state=READY;
      }
      return;
    }
    if(!calibrated)return;
    if(dt==0||dt>100){abort(BAD_TIMING,true);return;}
    const double corrected=r.gz-bias;
    const double increment=(previousRate+corrected)*0.5*dt/1000.0;
    yaw=wrap(yaw+increment);rate=previousRate=corrected;
    if(!active())return;
    progress+=increment;
    if(direction*progress< -3*DEG){abort(WRONG_DIRECTION);return;}
    const double remaining=fabs(initialError)-direction*progress;
    if(remaining< -TOLERANCE){abort(OVERSHOOT);return;}
    if(!settling()&&remaining<=TOLERANCE){state=powered()?COAST_POWERED:COAST_DRY;settleMs=stamp;}
    if(settling()){
      // Never re-enable PWM to hunt after entering the coast phase.
      if(fabs(errorAngle())<=TOLERANCE&&fabs(rate)<0.05){
        if(stamp-settleMs>=300){const bool wasDry=state==COAST_DRY;state=DONE;if(wasDry)dryVerified=true;}
      }else settleMs=stamp;
    }
  }
  void check(uint32_t now,bool valid){
    if(state!=CALIBRATING&&!active())return;
    if(!valid||!seen||now-sampleMs>100){abort(IMU_STALE,true);return;}
    if(state==CALIBRATING){if(now-startMs>=5000)abort(DEADLINE,true);return;}
    if(now-startMs>=(powered()?POWERED_LIMIT_MS:DRY_LIMIT_MS)){abort(DEADLINE);return;}
    if(now-heartbeatMs>=500)abort(HEARTBEAT_LOST);
  }
  double yawRateTarget()const{
    if(!drive()&&! (state==DRY))return 0;
    const double remaining=fabs(initialError)-direction*progress;
    if(remaining<=TOLERANCE)return 0;
    const double command=2.0*remaining;
    return direction*(command>0.45?0.45:command);
  }
  double rightWheelTarget()const{return yawRateTarget()*0.325/(2*0.05);}
  double leftWheelTarget()const{return -rightWheelTarget();}
};
}
