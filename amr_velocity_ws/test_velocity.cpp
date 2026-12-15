#include "firmware/AmrVelocity/Velocity.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

// Illustrative first-order plant with a 96-edge encoder. This is not a
// fitted motor model. Both controllers see the same simulated load change.
double simulate(bool closed, double gain, int target) {
  Wheel wheel;
  double speed=0, phase=0, distance=0;
  int applied=0;
  for (int ms=1;ms<=12000;++ms) {
    double load=ms<6000 ? 1.0 : .78;
    speed+=(gain*load*applied-speed)/130.;
    phase+=speed*.001*96/(2*M_PI);
    if (fabs(phase)>=1) {
      int sign=phase>0 ? 1 : -1;
      wheel.edge(sign,ms*1000u);
      phase-=sign;
    }
    if (ms%20==0) {
      wheel.update(wheel.ticks,wheel.edges,snapshotEncoderTiming(wheel.timing),ms*1000u,.020,target,false);
      applied=closed ? wheel.pwm : (target>0 ? 30 : -30);
      assert(!applied || (abs(applied)>=20 && abs(applied)<=45));
    }
    if (ms>8000) distance+=speed*.05*.001;
  }
  return distance/4.;
}

int main() {
  Targets t;
  assert(!t.accept("D 30 30",10));
  assert(!t.accept("W 1500 -1500",10));
  assert(!t.accept("V 15 -15",10));
  assert(!t.accept("V 1000 1000x",10));
  assert(t.accept("W -1463 1463",10) && t.spin);
  assert(t.accept("V 1200 1200",0xfffffff0u));
  t.expire(483); assert(t.left==1200);
  t.expire(484); assert(t.left==0 && t.right==0);
  WheelPID left,right;
  for(int i=0;i<100;i++) {
    int l=left.step(-1300,-1.1,true,.02), r=right.step(1300,1.1,true,.02);
    assert(l==-r && l<=-45 && l>=-65);
  }
  assert(left.step(0,1,true,.02)==0 && !left.integral && !left.residual);
  assert(right.step(1200,1.2,false,.02)==0 && right.integral==0);
  for(double gain: {.09,.126,.16}) {
    double baseline=simulate(false,gain,1200), closed=simulate(true,gain,1200);
    printf("Simulated gain %.3f: open-loop %.4f m/s, PID %.4f m/s (target 0.060)\n",gain,baseline,closed);
    assert(fabs(closed-.060)<.008 && fabs(closed-.060)<fabs(baseline-.060));
    assert(fabs(simulate(true,gain,-1200)+closed)<.001);
  }
  puts("PASS velocity controller, estimator, timeout, sign and PWM limits");
}
