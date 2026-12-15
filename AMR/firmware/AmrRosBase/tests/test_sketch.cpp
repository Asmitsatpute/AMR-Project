#include "native/stubs.h"
#include "../AmrRosBase.ino"
#include <cassert>
#include <string>
#include <algorithm>
static void advance(uint32_t duration){
 for(uint32_t t=0;t<duration;++t){++fakeMs;serviceControl();}
}
static uint32_t seq=0;
static void command(const std::string &body){
 char buffer[128];snprintf(buffer,sizeof(buffer),"V1 %lu 99 %lu %s",(unsigned long)safety.token,(unsigned long)++seq,body.c_str());
 std_msgs__msg__String msg;msg.data={buffer,strlen(buffer),sizeof(buffer)};commandCallback(&msg);
}
static void hello(){
 char buffer[128];snprintf(buffer,sizeof(buffer),"V1 %lu 99 0 HELLO",(unsigned long)safety.token);
 std_msgs__msg__String msg;msg.data={buffer,strlen(buffer),sizeof(buffer)};commandCallback(&msg);assert(safety.session==99);
}
static void handshake(){
 command("ARM 0");command("ARM 1");command("ZERO");
 if(safety.state!=State::ARMED_IDLE)fprintf(stderr,"Handshake failed at%u: state%u fault%u heading%u/%u healthy%d stationary%d seq%u\n",fakeMs,(unsigned)safety.state,(unsigned)safety.fault,(unsigned)heading.state,(unsigned)heading.error,safety.healthy,safety.stationary,safety.sequence);
 assert(safety.state==State::ARMED_IDLE);
}
static void disabled(){assert(leftPwm==0&&rightPwm==0&&levels[L_EN]==LOW&&levels[R_EN]==LOW);}
int main(){
 setup();disabled();assert(!safety.armed());advance(1200);disabled();
 assert(createEntities());hello();assert(imu.valid&&imu.identity==0x70);
 command("CAL");assert(safety.state==State::CALIBRATING);advance(3200);
 assert(safety.calibrated&&safety.healthy&&safety.state==State::DISARMED);disabled();
 // Reproduce the real bridge race: ZERO is already in flight when the5s
 // armed-idle permission expires. A late zero must not fault, rearm or renew.
 handshake();const uint32_t idleStart=safety.armedAt;
 for(unsigned i=0;i<49;++i){advance(100);command("ZERO");assert(safety.state==State::ARMED_IDLE);}
 const uint32_t oldCommand=safety.lastCommand;
 advance(100);assert(millis()-idleStart==ros_base::ARM_IDLE_MS);
 assert(safety.state==State::DISARMED);command("ZERO");
 assert(safety.fault==Fault::NONE&&safety.state==State::DISARMED);disabled();
 assert(safety.lastCommand==oldCommand&&!safety.armLow&&!safety.zeroSeen);
 for(unsigned i=0;i<3;++i){advance(100);command("ZERO");assert(safety.state==State::DISARMED&&safety.fault==Fault::NONE);}
 handshake();command("WHEELS 0 3 0");advance(210);
 assert(safety.active()&&leftPwm>=25&&leftPwm<=40&&rightPwm==0);
 assert(pwms[L_RPWM]>0&&pwms[L_LPWM]==0&&levels[L_EN]==HIGH&&levels[R_EN]==LOW);
 // A replay must not refresh the command watchdog.
 const uint32_t received=safety.lastCommand;--seq;command("WHEELS 0 3 0");assert(safety.lastCommand==received);
 advance(300);disabled();assert(safety.fault==Fault::COMMAND_TIMEOUT);
 assert(safety.first.observation.leftPwm>=25&&safety.first.leftTarget==3);
 command("CLEAR");assert(safety.fault==Fault::NONE);advance(350);
 handshake();command("WHEELS 1 1 -1");advance(210);
 assert(leftPwm>=50&&leftPwm<=65&&rightPwm>=50&&rightPwm<=65&&safety.active());
 assert(pwms[L_RPWM]>0&&pwms[L_LPWM]==0&&pwms[R_RPWM]>0&&pwms[R_LPWM]==0);
 // Opposite rotation while active must disable both sides, never reverse under power.
 command("WHEELS 1 -1 1");disabled();assert(safety.fault==Fault::INVALID_COMMAND);
 advance(350);command("CLEAR");handshake();command("WHEELS 1 -1 1");advance(210);
 assert(pwms[L_LPWM]>0&&pwms[L_RPWM]==0&&pwms[R_LPWM]>0&&pwms[R_RPWM]==0);
 std_msgs__msg__String msg;char stop[]="STOP";msg.data={stop,4,sizeof(stop)};commandCallback(&msg);disabled();
 advance(350);handshake();command("WHEELS 0 3 0");advance(210);
 command("WHEELS 0 0 0");disabled();assert(!safety.armed());
 // Fresh samples with failed I2C stop an active request; no autorearm on recovery.
 advance(350);handshake();command("WHEELS 0 3 0");advance(210);Wire.failed=true;advance(40);
 disabled();assert(safety.fault!=Fault::NONE&&!safety.armed());Wire.failed=false;
 advance(2500);assert(!safety.armed());disabled();
 // Published records retain integer ticks and distinct versioned wire identities.
 safety.observation.leftTicks=123456789;leftTicks=123456789;fakeMs+=500;
 publishFeedback();publishImu();publishStatus();
 assert(publications.size()>=3&&publications[0].rfind("B1,",0)==0);
 assert(publications[0].find("123456789")!=std::string::npos);
 assert(publications[1].rfind("I1,",0)==0&&publications[2].rfind("S1,",0)==0);
 assert(std::count(publications[0].begin(),publications[0].end(),',')==19);
 assert(std::count(publications[1].begin(),publications[1].end(),',')==13);
 assert(std::count(publications[2].begin(),publications[2].end(),',')==35);
 // Production transport bypasses Serial.write and returns bounded failures.
 assert(usbOpen(nullptr));sciMock.TDR.bytes.clear();
 uint8_t error=0;const uint8_t data[]={0x7e,0,0xff,0x7d};
 assert(usbWrite(nullptr,data,sizeof(data),&error)==sizeof(data)&&error==0);
 assert(sciMock.TDR.bytes==std::vector<uint8_t>(data,data+sizeof(data)));
 safety.fault=Fault::NONE;safety.stop();sciMock.SSR_b.TDRE=0;
 assert(usbWrite(nullptr,data,sizeof(data),&error)==0&&error==(uint8_t)ros_base::TxError::POLL_LIMIT);
 disabled();assert(txFailed&&safety.fault==Fault::TRANSPORT_TX);
 assert(usbWrite(nullptr,data,sizeof(data),&error)==0&&error==(uint8_t)ros_base::TxError::LATCHED);
 sciMock.SSR_b.TDRE=1;assert(usbOpen(nullptr));
 assert(!txFailed&&safety.fault==Fault::TRANSPORT_TX&&!safety.armed()); // No automatic fault-clear or rearm.
 destroyEntities();disabled();assert(safety.session==0&&!safety.connected);
 // The normal firmware must never expose remote deliberate-hang diagnostics.
 // Isolate this parser check from the earlier I2C fault and artificial tick jump.
 safety=ros_base::Safety{};heading=angle_test::Heading{};
 previousL=leftTicks;previousR=rightTicks;lastControl=millis();
 safety.connection(true,123,millis());assert(safety.hello(123,99,millis()));
 command("DIAG_HANG");assert(safety.fault==Fault::INVALID_COMMAND);disabled();
 puts("PASS: full sketch startup/calibration, session/arming, GPIO both turn signs, replay watchdog, zero stop, I2C fault, telemetry, disarmed teardown");
}
