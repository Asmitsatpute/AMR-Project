#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include "../AngleControl.h"
using H=angle_test::Heading;
using namespace angle_test;
static ImuReading level(double rate=.01){ImuReading r;r.az=9.80665;r.gz=rate;return r;}
static void calibrate(H &h,uint32_t base=0){
  assert(h.calibrate(base));
  for(uint32_t i=1;i<=150;++i){h.sample(level(),base+i*20,i);h.check(base+i*20,true);}
  assert(h.calibrated&&h.state==H::READY&&!h.dryVerified&&fabs(h.yaw)<1e-12);
  assert(fabs(h.bias-.01)<1e-12);
}
static void idealDry(H &h,double target){
  assert(h.begin(target,false,h.sampleMs));
  for(int i=0;i<3000&&h.active();++i){
    const double rate=h.yawRateTarget();
    const uint32_t stamp=h.sampleMs+20,seq=h.sequence+1;
    h.heartbeat(stamp);h.sample(level(.01+rate),stamp,seq);h.check(stamp,true);
    assert(!h.drive());
  }
  assert(h.state==H::DONE&&h.dryVerified&&fabs(h.errorAngle())<=TOLERANCE);
}
int main(){
  assert(fabs(TOLERANCE-DEG)<1e-12);
  H tight;calibrate(tight);assert(tight.begin(1.5,true,3000));assert(tight.drive());
  tight.stop();tight.clear();assert(tight.begin(.5,true,3000));assert(tight.settling()&&!tight.drive());
  H h;assert(!h.begin(90,true,0));calibrate(h);
  assert(h.begin(30,true,3000));assert(h.drive()&&!h.dryVerified);
  assert(h.leftWheelTarget()<0&&h.rightWheelTarget()>0);
  h.stop();h.clear();
  assert(!h.begin(std::numeric_limits<double>::quiet_NaN(),false,3000));
  assert(!h.begin(std::numeric_limits<double>::infinity(),false,3000));
  idealDry(h,37.5);
  // Absolute calibrated-zero target: repeating 37.5 must not add another turn.
  assert(h.begin(37.5,false,h.sampleMs));assert(h.settling()&&h.yawRateTarget()==0);
  h.stop();h.clear();idealDry(h,270);
  assert(fabs(h.target+90*DEG)<1e-12);
  h.clear();idealDry(h,-170);
  h.clear();idealDry(h,170); // Shortest path crosses +/-180.
  assert(shortest(-170*DEG,170*DEG)>0);
  assert(shortest(170*DEG,-170*DEG)<0);
  assert(fabs(shortest(PI_VALUE,0)-PI_VALUE)<1e-12);
  H large;calibrate(large);assert(large.begin(1e300,false,3000));assert(std::isfinite(large.target));
  H power;calibrate(power);idealDry(power,0);
  assert(power.begin(90,true,power.sampleMs));assert(power.drive());
  assert(power.leftWheelTarget()<0&&power.rightWheelTarget()>0);
  assert(fabs(power.yawRateTarget())<=.45);
  assert(fabs(power.rightWheelTarget()-power.yawRateTarget()*.325/(2*.05))<1e-12);
  assert(!power.begin(-90,true,power.sampleMs)); // No extension/retarget.
  power.stop();assert(!power.active()&&!power.dryVerified);
  assert(PWM_MIN==50&&RIGHT_TURN_PWM_MIN==50&&PWM_MAX==65);
  assert(wheelPwm(0,0)==0&&wheelPwm(1,10)==50&&wheelPwm(-1,-10)==50);
  assert(wheelPwm(10,0)==65&&wheelPwm(-1,-.5)>=50);
  assert(wheelPwm(1,std::numeric_limits<double>::quiet_NaN())==0);
  assert(wheelPwm(1,0,RIGHT_TURN_WHEEL_KP)==50);
  assert(wheelPwm(1,0,LEFT_TURN_WHEEL_KP)==50);
  assert(wheelPwm(100,0,RIGHT_TURN_WHEEL_KP)==65);
  assert(wheelPwm(1,100,RIGHT_TURN_WHEEL_KP)==50);
  assert(wheelPwm(0,0,RIGHT_TURN_WHEEL_KP)==0);
  assert(wheelPwm(1,100,RIGHT_TURN_WHEEL_KP,RIGHT_TURN_PWM_MIN)==50);
  assert(wheelPwm(100,0,RIGHT_TURN_WHEEL_KP,RIGHT_TURN_PWM_MIN)==65);
  assert(wheelPwm(0,0,RIGHT_TURN_WHEEL_KP,RIGHT_TURN_PWM_MIN)==0);
  for(int error=-100;error<=100;++error){
    const auto output=wheelPwm(1,error,RIGHT_TURN_WHEEL_KP,RIGHT_TURN_PWM_MIN);
    assert(output>=50&&output<=65);
  }
  H moved;moved.calibrate(0);moved.sample(level(.5),20,1);assert(moved.error==H::CAL_MOVED);
  H tilted;tilted.calibrate(0);auto r=level();r.az=0;r.ax=9.81;
  tilted.sample(r,20,1);assert(tilted.error==H::BAD_MOUNT&&!tilted.calibrated);
  H stale;calibrate(stale);stale.begin(30,false,3000);stale.check(3101,true);
  assert(stale.error==H::IMU_STALE&&!stale.calibrated);
  H gap;calibrate(gap);gap.sample(level(),3200,151);assert(gap.error==H::BAD_TIMING);
  H zero;calibrate(zero);zero.sample(level(),3000,151);assert(zero.error==H::BAD_TIMING);
  H reset;calibrate(reset);reset.sample(level(),3020,1);assert(reset.error==H::BAD_TIMING);
  H heartbeat;calibrate(heartbeat);heartbeat.begin(-30,false,3000);
  for(uint32_t i=151;i<=175;++i){heartbeat.sample(level(),i*20,i);heartbeat.check(i*20,true);}
  assert(heartbeat.error==H::HEARTBEAT_LOST);
  H deadline;calibrate(deadline);idealDry(deadline,0);deadline.begin(120,true,deadline.sampleMs);
  const uint32_t start=deadline.startMs;
  for(int i=0;i<750&&deadline.active();++i){
    const uint32_t stamp=deadline.sampleMs+20,seq=deadline.sequence+1;
    deadline.heartbeat(stamp);deadline.sample(level(),stamp,seq);deadline.check(stamp,true);
  }
  assert(deadline.error==H::DEADLINE&&deadline.sampleMs-start==15000&&!deadline.drive());
  H wrong;calibrate(wrong);wrong.begin(45,false,3000);
  for(int i=0;i<100&&wrong.active();++i){
    const uint32_t stamp=wrong.sampleMs+20,seq=wrong.sequence+1;
    wrong.heartbeat(stamp);wrong.sample(level(-.5),stamp,seq);wrong.check(stamp,true);
  }
  assert(wrong.error==H::WRONG_DIRECTION);
  H overshoot;calibrate(overshoot);overshoot.begin(10,false,3000);
  for(int i=0;i<100&&overshoot.active();++i){
    const uint32_t stamp=overshoot.sampleMs+20,seq=overshoot.sequence+1;
    overshoot.heartbeat(stamp);overshoot.sample(level(1),stamp,seq);overshoot.check(stamp,true);
  }
  assert(overshoot.error==H::OVERSHOOT);
  H wrapTime;calibrate(wrapTime,0xfffff800u);idealDry(wrapTime,-15);
  H diagnostic;calibrate(diagnostic);assert(diagnostic.begin(45,true,3000));
  auto low=level();low.az=0.7*9.80665;
  diagnostic.sample(low,3020,151);
  assert(diagnostic.error==H::BAD_MOUNT&&!diagnostic.calibrated);
  assert(diagnostic.mountFault.valid&&diagnostic.mountFault.cause==2);
  assert(diagnostic.mountFault.sampleMs==3020&&diagnostic.mountFault.sequence==151);
  assert(diagnostic.mountFault.state==H::POWERED&&diagnostic.mountFault.az==low.az);
  auto high=level();high.az=2*9.80665;diagnostic.sample(high,3040,152);
  assert(diagnostic.mountFault.sampleMs==3020&&diagnostic.mountFault.cause==2);
  diagnostic.clear();assert(diagnostic.mountFault.valid);
  assert(diagnostic.calibrate(3040));assert(!diagnostic.mountFault.valid);
  // Verify the operator-selected1.5g upper bound and unchanged lower/upright checks.
  for(int ax=-20;ax<=20;ax+=4)for(int ay=-20;ay<=20;ay+=4)for(int az=-20;az<=20;az+=4){
    H check;auto reading=level();reading.ax=ax;reading.ay=ay;reading.az=az;
    const double g=sqrt(double(ax*ax+ay*ay+az*az));
    const bool rejected=!std::isfinite(g)||g<0.8*9.80665||g>1.5*9.80665||reading.az/g<0.94;
    check.sample(reading,20,1);
    assert((check.error==H::BAD_MOUNT)==rejected);
    assert(check.mountFault.valid==rejected);
  }
  H permitted;auto within=level();within.az=1.49*9.80665;permitted.sample(within,20,1);
  assert(permitted.error==H::OK&&!permitted.mountFault.valid);
  H excessive;within.az=1.51*9.80665;excessive.sample(within,20,1);
  assert(excessive.error==H::BAD_MOUNT&&excessive.mountFault.cause==4);
  H nonfinite;auto nanReading=level();nanReading.ax=std::numeric_limits<double>::quiet_NaN();
  nonfinite.sample(nanReading,20,1);assert(nonfinite.mountFault.cause==1);
  puts("PASS: control/calibration/stops, first-fault snapshot preserved/reset, configured1.5g mount predicate over1331 vectors plus threshold boundaries");

}
