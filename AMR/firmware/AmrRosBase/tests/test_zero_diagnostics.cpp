#define AMR_ZERO_OUTPUT_DIAGNOSTICS 1
#include "native/stubs.h"
#include "../AmrRosBase.ino"
#include <cassert>
int main(){
 setup();
 // Exercise the same actuator entry with maximum requested outputs. Isolation
 // must win regardless of caller state, mode or ramped targets.
 for(Mode mode:{Mode::DRIVE,Mode::TURN,Mode::ANGLE}){
  safety.state=State::ACTIVE;safety.mode=mode;rampedL=3;rampedR=-3;
  applyOutputs(60,60);
  assert(levels[L_EN]==LOW&&levels[R_EN]==LOW&&leftPwm==0&&rightPwm==0);
  assert(pwms[L_RPWM]==0&&pwms[L_LPWM]==0&&pwms[R_RPWM]==0&&pwms[R_LPWM]==0);
 }
 safety.stop();assert(usbOpen(nullptr));
 txPort.forceReadyTimeout=true;uint8_t error=0,byte=0x7e;
 assert(usbWrite(nullptr,&byte,1,&error)==0);
 assert(error==(uint8_t)ros_base::TxError::POLL_LIMIT&&txFailed);
 assert(!txPort.forceReadyTimeout&&!txPort.forceCompleteTimeout); // Injection is one-shot.
 assert(safety.fault==Fault::TRANSPORT_TX&&!safety.armed());
 assert(usbOpen(nullptr));assert(safety.fault==Fault::TRANSPORT_TX);
 puts("PASS: full diagnostic build forces all outputsLOW across modes; one-shot UART fault latches without rearming");
}
