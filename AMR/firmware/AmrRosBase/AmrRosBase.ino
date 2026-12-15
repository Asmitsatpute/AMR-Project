// UNO R4 WiFi, ROS 2 Jazzy, USB micro-ROS commissioning base.
// Uploaded battery-off2026-12-12; ZERO-only ROS checks passed. Powered motion unvalidated.
// No autonomous waypoint mission. See TELEOP.md for the explicit-arm Twist adapter.
// Battery OFF for upload. Independent physical power disconnect and enable
// pull-downs required. Disable means COAST, not mechanical brake or certified E-stop.
// No current/voltage/temperature/E-stop sensors are wired; do not infer protection.
// micro-ROS communication and message support.
#include <amr_microros_usb.h> // Project-local USB transport and micro-ROS declarations; excludes Wi-Fi transport.
#include <rcl/rcl.h> // ROS client API: node, publisher, subscription and allocator types/functions.
#include <rclc/rclc.h> // Convenience functions for initializing ROS entities on the microcontroller.
#include <rclc/executor.h> // Executor that processes incoming commands and invokes their callback.
#include <std_msgs/msg/string.h> // std_msgs/String message structure used by the versioned command/telemetry protocol.
#include <std_msgs/msg/detail/string__rosidl_typesupport_microxrcedds_c.h> // String serialization type support for Micro XRCE-DDS.

// Board peripherals and standard C utilities.
#include <AmrWire32.h> // Project-local I2C driver with 32-byte buffers; do not also include stock Wire.
#include <WDT.h> // UNO R4 hardware watchdog; resets the MCU if the main loop stops refreshing it.
#include <limits.h> // Integer limits supplied by the standard C implementation.
#include <stdio.h> // snprintf() for bounded telemetry formatting.
#include <string.h> // String comparison, length checks and other command-buffer operations.

// Project control, safety and protocol components.
#include "BaseSafety.h" // Actuator states, fault records, command gates, limits and linear wheel PID.
#include "BaseProtocol.h" // Validates and parses versioned commands, session identifiers and sequence numbers.
#include "AngleControl.h" // Gyro calibration, relative yaw and bounded angle control; also includes Mpu6050.h.
#include "SpeedEstimator.h" // Encoder timing helpers and hybrid pulse-period/count-window wheel-speed estimator.
#include "BoundedTx.h" // Clock- and poll-bounded byte transmitter; no UART completion interrupt dependency.
#include "UnoR4PolledTx.h" // Board-specific SCI9 polled TX; core Serial still provides baud setup and RX.
#define STRING_TYPE ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_microxrcedds_c,std_msgs,msg,String)()
using ros_base::State;using ros_base::Mode;using ros_base::Fault;
constexpr uint8_t LA=2,LB=4,RA=3,RB=5;
constexpr uint8_t L_RPWM=6,L_LPWM=9,L_EN=7,R_RPWM=10,R_LPWM=11,R_EN=8;
volatile int32_t leftTicks=0,rightTicks=0;
volatile uint32_t leftEdges=0,rightEdges=0;
volatile EncoderTiming leftTiming={},rightTiming={};
ros_base::Safety safety;
angle_test::Heading heading;
Mpu6050Reader<TwoWire> imu(Wire);
HybridSpeedEstimator leftEstimator,rightEstimator;
SpeedEstimatorConfig speedConfig;
ros_base::LinearPid leftPid,rightPid;
int32_t previousL=0,previousR=0;
uint32_t previousLE=0,previousRE=0,lastLeftEdge=0,lastRightEdge=0;
uint32_t lastControl=0,lastFeedback=0,lastImu=0,lastStatus=0,lastPing=0;
uint32_t nonce=1,resetBits=0,maximumServiceMs=0,maximumSampleMs=0,lastService=0;
uint32_t trackingSince=0,angleDoneSince=0,lastSampleInterval=0;
bool wdtOk=false,txFailed=false;
ros_base::UnoR4PolledTx txPort;
ros_base::MicrosClock txClock;
double leftSpeed=0,rightSpeed=0,rampedL=0,rampedR=0;
uint8_t leftPwm=0,rightPwm=0;
int8_t leftDirection=0,rightDirection=0;
// Persistent allocator: executor retains this pointer through teardown.
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t feedbackPublisher,imuPublisher,statusPublisher;
rcl_subscription_t commandSubscription;
rclc_executor_t executor;
bool supportOk=false,nodeOk=false,feedbackOk=false,imuOk=false,statusOk=false,subscriptionOk=false,executorOk=false;
std_msgs__msg__String commandMessage,outputMessage;
char commandBuffer[128],outputBuffer[512];
Fault lastReportedFault=Fault::NONE;

// Unsigned arithmetic avoids signed overflow inside long-running ISR counters.
void leftISR(){
 const int8_t d=digitalRead(LB)==HIGH?1:-1;recordEncoderEdge(leftTiming,micros(),d);
 leftTicks=(int32_t)((uint32_t)leftTicks+(uint32_t)(int32_t)d);++leftEdges;
}
void rightISR(){
 const int8_t d=digitalRead(RB)==HIGH?-1:1;recordEncoderEdge(rightTiming,micros(),d);
 rightTicks=(int32_t)((uint32_t)rightTicks+(uint32_t)(int32_t)d);++rightEdges;
}
void disableOutputs(){
 digitalWrite(L_EN,LOW);digitalWrite(R_EN,LOW);
 if(leftPwm||leftDirection){analogWrite(L_RPWM,0);analogWrite(L_LPWM,0);}
 if(rightPwm||rightDirection){analogWrite(R_RPWM,0);analogWrite(R_LPWM,0);}
 leftPwm=rightPwm=0;leftDirection=rightDirection=0;
 rampedL=rampedR=0;leftPid.reset();rightPid.reset();
}
void observe(){
 auto &o=safety.observation;
 noInterrupts();o.leftTicks=leftTicks;o.rightTicks=rightTicks;interrupts();
 const uint32_t now=millis();
 o.commandAge=safety.armed()?now-safety.lastCommand:0;o.sensorAge=now-imu.sampleMs;
 o.sampleInterval=lastSampleInterval;o.leftSpeed=leftSpeed;o.rightSpeed=rightSpeed;
 o.leftPwm=leftPwm;o.rightPwm=rightPwm;
 const auto &r=imu.reading;o.ax=r.ax;o.ay=r.ay;o.az=r.az;o.gx=r.gx;o.gy=r.gy;o.gz=r.gz;
}
void fault(Fault code,uint16_t detail=0){
 observe();safety.trip(code,millis(),detail);disableOutputs();heading.stop();
}
void stopRequested(){safety.stop();heading.stop();disableOutputs();}
Fault headingFault(){
 switch(heading.error){
 case angle_test::Heading::BAD_TIMING:return Fault::IMU_TIMING;
 case angle_test::Heading::BAD_MOUNT:return Fault::IMU_MOUNT;
 case angle_test::Heading::CAL_MOVED:return Fault::CALIBRATION;
 case angle_test::Heading::IMU_STALE:return Fault::IMU_STALE;
 case angle_test::Heading::HEARTBEAT_LOST:return Fault::COMMAND_TIMEOUT;
 case angle_test::Heading::DEADLINE:return Fault::ACTION_DEADLINE;
 case angle_test::Heading::WRONG_DIRECTION:return Fault::HEADING_DIRECTION;
 case angle_test::Heading::OVERSHOOT:return Fault::HEADING_OVERSHOOT;
 default:return Fault::INTERNAL;
 }
}
void checkSafety(){
 const uint32_t now=millis();observe();
 heading.check(now,imu.valid);
 if(heading.state==angle_test::Heading::FAULT&&heading.error!=angle_test::Heading::EXTERNAL_STOP&&safety.fault==Fault::NONE)
  fault(headingFault(),(uint16_t)heading.error);
 safety.calibrated=heading.calibrated;
 safety.healthy=wdtOk&&imu.valid&&heading.fresh(now)&&heading.state!=angle_test::Heading::FAULT;
 safety.stationary=safety.healthy&&fabs(heading.rate)<.05&&fabs(leftSpeed)<.2&&fabs(rightSpeed)<.2&&
                   now-lastLeftEdge>=300&&now-lastRightEdge>=300;
 if(safety.state==State::CALIBRATING&&heading.state==angle_test::Heading::READY)safety.state=State::DISARMED;
 safety.tick(now);
 if(safety.active()&&safety.mode==Mode::ANGLE&&heading.state==angle_test::Heading::DONE){
  if(fabs(heading.errorAngle())>angle_test::TOLERANCE){fault(Fault::HEADING_OVERSHOOT);}
  else if(safety.stationary){
   if(!angleDoneSince)angleDoneSince=now;
   if(now-angleDoneSince>=300)safety.stop();
  }else angleDoneSince=0;
 }
 if(!safety.active()||(safety.mode==Mode::ANGLE&&!heading.drive()))disableOutputs();
 if(!safety.armed()&&heading.active())heading.stop();
 if(!imu.ready&&imu.errors&&now>3000&&safety.fault==Fault::NONE){
  const bool unknown=imu.identity!=0&&imu.identity!=0x68&&imu.identity!=0x70;
  fault(unknown?Fault::IMU_ID:Fault::IMU_NOT_FOUND,imu.identity);
 }
}
void writeSide(uint8_t enable,uint8_t positive,uint8_t negative,double target,uint8_t pwm,uint8_t &applied,int8_t &direction){
 const int8_t next=target>0?1:target<0?-1:0;
 if(!pwm||!next){
  digitalWrite(enable,LOW);
  if(applied){analogWrite(positive,0);analogWrite(negative,0);}
  applied=0;direction=0;return;
 }
 if(direction&&direction!=next){fault(Fault::ENCODER_DIRECTION,10);return;}
 if(applied!=pwm||direction!=next){analogWrite(next>0?negative:positive,0);analogWrite(next>0?positive:negative,pwm);}
 applied=pwm;direction=next;digitalWrite(enable,HIGH);
}
void applyOutputs(uint8_t left,uint8_t right){
#if defined(AMR_ZERO_OUTPUT_DIAGNOSTICS)
 // Diagnostic build can exercise full ROS/control/watchdog paths but NEVER drive.
 (void)left;(void)right;disableOutputs();return;
#endif
 checkSafety();if(!safety.active())return;
 if(safety.mode==Mode::ANGLE&&!heading.drive())return;
 writeSide(L_EN,L_RPWM,L_LPWM,rampedL,left,leftPwm,leftDirection);
 if(!safety.active())return;
 // Physical forward on the RIGHT bridge is LPWM.
 writeSide(R_EN,R_LPWM,R_RPWM,rampedR,right,rightPwm,rightDirection);
}
double slew(double current,double target,double dt){
 if(target==0)return 0; // Stop must not wait for a ramp.
 const double step=1.5*dt;
 return current+fmax(-step,fmin(step,target-current));
}
void updateControl(){
 const uint32_t now=millis(),elapsed=now-lastControl;if(elapsed<ros_base::CONTROL_MS)return;
 if(elapsed>ros_base::CONTROL_MAX_MS&&safety.armed())fault(Fault::CONTROL_DEADLINE,(uint16_t)fmin(65535.,elapsed));
 noInterrupts();const int32_t l=leftTicks,r=rightTicks;
 const uint32_t le=leftEdges,re=rightEdges,nowUs=micros();
 const EncoderTiming lt=snapshotEncoderTiming(leftTiming),rt=snapshotEncoderTiming(rightTiming);interrupts();
 const int32_t dl=(int32_t)((uint32_t)l-(uint32_t)previousL),dr=(int32_t)((uint32_t)r-(uint32_t)previousR);
 const double dt=elapsed/1000.0;
 // Physical bound includes startup/coasting; detects counter corruption without int32 overflow.
 if(fabs((double)dl)>12*dt*96/(2*angle_test::PI_VALUE)+3||fabs((double)dr)>12*dt*96/(2*angle_test::PI_VALUE)+3)
  fault(Fault::ENCODER_JUMP);
 leftSpeed=leftEstimator.update(lt,le-previousLE,dl,dt,nowUs,speedConfig);
 rightSpeed=rightEstimator.update(rt,re-previousRE,dr,dt,nowUs,speedConfig);
 if(le!=previousLE)lastLeftEdge=now;if(re!=previousRE)lastRightEdge=now;
 previousL=l;previousR=r;previousLE=le;previousRE=re;lastControl=now;
 if(!isfinite(leftSpeed)||!isfinite(rightSpeed)){fault(Fault::INTERNAL,1);return;}
 if(fabs(leftSpeed)>ros_base::OVERSPEED||fabs(rightSpeed)>ros_base::OVERSPEED){fault(Fault::OVERSPEED);return;}
 checkSafety();if(!safety.active())return;
 if(safety.mode==Mode::ANGLE){safety.leftTarget=heading.leftWheelTarget();safety.rightTarget=heading.rightWheelTarget();}
 // Check raw displacement against the direction applied over the PREVIOUS interval.
 if((leftPwm&&leftDirection*dl<=-2)||(rightPwm&&rightDirection*dr<=-2)){fault(Fault::ENCODER_DIRECTION);return;}
 if((leftPwm&&now-lastLeftEdge>=1000)||(rightPwm&&now-lastRightEdge>=1000)){fault(Fault::ENCODER_MISSING);return;}
 const bool tracking=now-safety.actionAt>2000&&
  ((leftPwm&&fabs(fabs(leftSpeed)-fabs(rampedL))>2)||(rightPwm&&fabs(fabs(rightSpeed)-fabs(rampedR))>2));
 if(tracking){if(!trackingSince)trackingSince=now;if(now-trackingSince>=2000){fault(Fault::TRACKING_ERROR);return;}}
 else trackingSince=0;
 rampedL=slew(rampedL,safety.leftTarget,dt);rampedR=slew(rampedR,safety.rightTarget,dt);
 uint8_t left=0,right=0;
 if(safety.mode==Mode::DRIVE){
  left=leftPid.output(rampedL,leftSpeed,safety.config.left,dt);
  right=rightPid.output(rampedR,rightSpeed,safety.config.right,dt);
 }else{
  const double kp=rampedL>0?angle_test::RIGHT_TURN_WHEEL_KP:angle_test::LEFT_TURN_WHEEL_KP;
  left=angle_test::wheelPwm(rampedL,leftSpeed,kp);right=angle_test::wheelPwm(rampedR,rightSpeed,kp);
 }
 applyOutputs(left,right);
}
void serviceControl(){
 const uint32_t now=millis();
 if(lastService&&now-lastService>maximumServiceMs)maximumServiceMs=now-lastService;
 lastService=now;
 checkSafety();
 const uint32_t seq=imu.sequence,previousStamp=imu.sampleMs;
 imu.poll(now,!safety.armed());
 if(imu.valid&&imu.sequence!=seq){
  lastSampleInterval=seq?imu.sampleMs-previousStamp:0;
  if(lastSampleInterval>maximumSampleMs)maximumSampleMs=lastSampleInterval;
  heading.sample(imu.reading,imu.sampleMs,imu.sequence);
 }
 checkSafety();updateControl();checkSafety();
}
void commandCallback(const void *input){
 serviceControl();
 const auto *msg=(const std_msgs__msg__String *)input;
 if(!msg->data.data||msg->data.size>=msg->data.capacity||msg->data.data[msg->data.size]!='\0'||
    strlen(msg->data.data)!=msg->data.size){fault(Fault::INVALID_COMMAND,1);return;}
 ros_base::Command c;
 if(!ros_base::parse(msg->data.data,c)){fault(Fault::INVALID_COMMAND,2);return;}
 if(c.stop){stopRequested();return;}
 if(c.hello){safety.hello(c.token,c.session,millis());checkSafety();return;}
 if(!safety.envelope(c.token,c.session,c.sequence))return; // Replays never refresh a watchdog.
#if defined(AMR_ZERO_OUTPUT_DIAGNOSTICS)
 // These commands DO NOT EXIST in the normal build. Outputs are forcedLOW above.
 if(!safety.armed()&&c.count==0){
  if(!strcmp(c.operation,"DIAG_TX_READY")){txPort.forceReadyTimeout=true;return;}
  if(!strcmp(c.operation,"DIAG_TX_COMPLETE")){txPort.forceCompleteTimeout=true;return;}
  if(!strcmp(c.operation,"DIAG_HANG")){disableOutputs();for(;;){} }
 }
#endif
 const uint32_t now=millis();bool accepted=false;
 if(!strcmp(c.operation,"ARM")&&c.count==1&&(c.values[0]==0||c.values[0]==1)){
  if(c.values[0]==0){stopRequested();accepted=safety.arm(false,now);}
  else accepted=safety.arm(true,now);
 }else if(!strcmp(c.operation,"CLEAR")&&c.count==0){
  // Clear only with usable fresh sensors and physically stationary measurements.
  const bool sensors=wdtOk&&imu.valid&&now-imu.sampleMs<=100;
  const bool still=fabs(leftSpeed)<.2&&fabs(rightSpeed)<.2&&fabs(imu.reading.gz-heading.bias)<.05&&
    now-lastLeftEdge>=300&&now-lastRightEdge>=300;
  safety.healthy=sensors;safety.stationary=still;
  accepted=safety.clear(now);if(accepted)heading.clear();
 }else if(!strcmp(c.operation,"RELEASE")&&c.count==0&&!safety.armed()&&safety.state!=State::CALIBRATING){
  stopRequested();if(!++nonce)++nonce;safety.token=nonce;safety.session=safety.sequence=0;accepted=true;
 }else if(!strcmp(c.operation,"CAL")&&c.count==0&&!safety.armed()&&safety.fault==Fault::NONE&&
          imu.valid&&now-imu.sampleMs<=100&&fabs(leftSpeed)<.2&&fabs(rightSpeed)<.2&&
          now-lastLeftEdge>=300&&now-lastRightEdge>=300){
  disableOutputs();accepted=heading.calibrate(now);if(accepted)safety.state=State::CALIBRATING;
 }else if(!strcmp(c.operation,"ZERO")&&c.count==0){accepted=safety.zero(now);
 }else if(!strcmp(c.operation,"WHEELS")&&c.count==3&&(c.values[0]==0||c.values[0]==1)){
  const Mode mode=c.values[0]==0?Mode::DRIVE:Mode::TURN;
  const bool starting=!safety.active();accepted=safety.motion(mode,c.values[1],c.values[2],now);
  if(accepted&&starting){lastLeftEdge=lastRightEdge=now;trackingSince=0;leftPid.reset();rightPid.reset();}
 }else if(!strcmp(c.operation,"ANGLE")&&c.count==1&&fabs(c.values[0])<=180){
  // Absolute yaw relative to stationary calibration zero, not an incremental angle.
  if(safety.angle(now)){
   accepted=heading.begin(c.values[0],true,now);
   if(accepted){lastLeftEdge=lastRightEdge=now;trackingSince=angleDoneSince=0;}
  }
 }else if(!strcmp(c.operation,"KEEP")&&c.count==0){
  accepted=safety.heartbeat(now);if(accepted)heading.heartbeat(now);
 }else if(!strcmp(c.operation,"CONFIG")&&c.count==8&&!safety.armed()&&safety.state!=State::CALIBRATING){
  ros_base::Config candidate;
  candidate.left={c.values[0],c.values[1],c.values[2],c.values[3]};
  candidate.right={c.values[4],c.values[5],c.values[6],c.values[7]};
  if(candidate.valid()){safety.config=candidate;leftPid.reset();rightPid.reset();accepted=true;}
  else {fault(Fault::INVALID_CONFIG);return;}
 }
 if(!accepted)fault(Fault::INVALID_COMMAND,3);
 if(accepted&&safety.active()&&safety.mode!=Mode::ANGLE){
  if(safety.leftTarget==0){writeSide(L_EN,L_RPWM,L_LPWM,0,0,leftPwm,leftDirection);rampedL=0;leftPid.reset();}
  if(safety.rightTarget==0){writeSide(R_EN,R_LPWM,R_RPWM,0,0,rightPwm,rightDirection);rampedR=0;rightPid.reset();}
  if(safety.leftTarget==0&&safety.rightTarget==0)stopRequested();
 }
 checkSafety();
}

// UART/XRCE transport retained from the previously diagnosed working project.
bool usbOpen(struct uxrCustomTransport *){
 static bool initialized=false;
 if(!initialized){Serial.begin(115200);initialized=true;}
 // Logical transport recovery never clears the actuator fault or rearms.
 if(txFailed&&safety.armed())return false;
 if(!txPort.prepare())return false;
 txFailed=false;return true;
}
bool usbClose(struct uxrCustomTransport *){return true;}
size_t usbWrite(struct uxrCustomTransport *,const uint8_t *buffer,size_t length,uint8_t *error){
 *error=0;
 if(txFailed){*error=(uint8_t)ros_base::TxError::LATCHED;return 0;}
 // Retain bytewise framing, but avoid core UART::write's unbounded IRQ wait.
 const auto result=ros_base::boundedTransmit(txPort,txClock,buffer,length,[](){serviceControl();});
 if(result.error!=ros_base::TxError::NONE){
  *error=(uint8_t)result.error;txFailed=true;txPort.stop();
#if defined(AMR_ZERO_OUTPUT_DIAGNOSTICS)
  txPort.clearInjection(); // One-shot fault; permit a NEW logical transport to report it.
#endif
  // First latch the local fault and lower motor enables; no ROS calls here.
  fault(Fault::TRANSPORT_TX,(uint16_t)result.error);
 }
 return result.completed;
}
size_t usbRead(struct uxrCustomTransport *,uint8_t *buffer,size_t length,int timeout,uint8_t *error){
 *error=0;const uint32_t start=millis();
 do{
  size_t count=0;while(count<length&&Serial.available()>0){const int v=Serial.read();if(v>=0)buffer[count++]=(uint8_t)v;}
  if(count)return count;if(timeout<=0)return 0;delay(1);
 }while(millis()-start<(uint32_t)timeout);return 0;
}
void ignoreReturn(rcl_ret_t result){(void)result;}
void destroyEntities(){
 stopRequested();safety.connection(false,++nonce,millis());disableOutputs();
 if(supportOk)rmw_uros_set_context_entity_destroy_session_timeout(rcl_context_get_rmw_context(&support.context),0);
 if(executorOk)ignoreReturn(rclc_executor_fini(&executor));
 if(subscriptionOk)ignoreReturn(rcl_subscription_fini(&commandSubscription,&node));
 if(statusOk)ignoreReturn(rcl_publisher_fini(&statusPublisher,&node));
 if(imuOk)ignoreReturn(rcl_publisher_fini(&imuPublisher,&node));
 if(feedbackOk)ignoreReturn(rcl_publisher_fini(&feedbackPublisher,&node));
 if(nodeOk)ignoreReturn(rcl_node_fini(&node));if(supportOk)ignoreReturn(rclc_support_fini(&support));
 supportOk=nodeOk=feedbackOk=imuOk=statusOk=subscriptionOk=executorOk=false;
}
bool createEntities(){
 support={};node=rcl_get_zero_initialized_node();executor=rclc_executor_get_zero_initialized_executor();
 feedbackPublisher=rcl_get_zero_initialized_publisher();imuPublisher=rcl_get_zero_initialized_publisher();
 statusPublisher=rcl_get_zero_initialized_publisher();commandSubscription=rcl_get_zero_initialized_subscription();
 commandMessage={};commandMessage.data.data=commandBuffer;commandMessage.data.capacity=sizeof(commandBuffer);
 outputMessage={};outputMessage.data.data=outputBuffer;outputMessage.data.capacity=sizeof(outputBuffer);
 allocator=rcl_get_default_allocator();
 if(rclc_support_init(&support,0,NULL,&allocator)!=RCL_RET_OK)return false;supportOk=true;
 if(rclc_node_init_default(&node,"amr_ros_base","",&support)!=RCL_RET_OK)return false;nodeOk=true;
 if(rclc_publisher_init_best_effort(&feedbackPublisher,&node,STRING_TYPE,"amr/base/feedback")!=RCL_RET_OK)return false;feedbackOk=true;
 if(rclc_publisher_init_best_effort(&imuPublisher,&node,STRING_TYPE,"amr/base/imu")!=RCL_RET_OK)return false;imuOk=true;
 if(rclc_publisher_init_best_effort(&statusPublisher,&node,STRING_TYPE,"amr/base/status")!=RCL_RET_OK)return false;statusOk=true;
 rmw_qos_profile_t qos=rmw_qos_profile_sensor_data;qos.history=RMW_QOS_POLICY_HISTORY_KEEP_LAST;qos.depth=1;
 qos.durability=RMW_QOS_POLICY_DURABILITY_VOLATILE;
 if(rclc_subscription_init(&commandSubscription,&node,STRING_TYPE,"amr/base/command",&qos)!=RCL_RET_OK)return false;subscriptionOk=true;
 if(rclc_executor_init(&executor,&support.context,1,&allocator)!=RCL_RET_OK)return false;executorOk=true;
 if(rclc_executor_add_subscription(&executor,&commandSubscription,&commandMessage,commandCallback,ON_NEW_DATA)!=RCL_RET_OK)return false;
 if(rclc_executor_prepare(&executor)!=RCL_RET_OK)return false;
 if(!++nonce)++nonce;safety.connection(true,nonce,millis());return true;
}
void publish(rcl_publisher_t &publisher,std_msgs__msg__String &message,int size){
 if(size<0||(size_t)size>=sizeof(outputBuffer)){fault(Fault::INTERNAL,2);return;}
 message.data.size=(size_t)size;
 if(rcl_publish(&publisher,&message,NULL)!=RCL_RET_OK)fault(Fault::AGENT_LOST);
}
void publishFeedback(){
 const uint32_t now=millis();if(now-lastFeedback<50)return;lastFeedback=now;
 observe();const auto &o=safety.observation;
 const int n=snprintf(outputBuffer,sizeof(outputBuffer),
  "B1,%lu,%lu,%lu,%lu,%u,%u,%u,%ld,%ld,%.5f,%.5f,%.5f,%.5f,%u,%u,%.4f,%.5f,%u,%lu",
  (unsigned long)now,(unsigned long)safety.token,(unsigned long)safety.session,(unsigned long)safety.sequence,
  (unsigned)safety.state,(unsigned)safety.mode,(unsigned)safety.fault,(long)o.leftTicks,(long)o.rightTicks,
  leftSpeed,rightSpeed,safety.leftTarget,safety.rightTarget,leftPwm,rightPwm,
  heading.yaw/angle_test::DEG,heading.rate,heading.fresh(now)?1:0,(unsigned long)o.commandAge);
 publish(feedbackPublisher,outputMessage,n);
}
void publishImu(){
 const uint32_t now=millis();if(now-lastImu<50)return;lastImu=now;
 const bool fresh=imu.valid&&now-imu.sampleMs<=100;const double bad=NAN;const auto &r=imu.reading;
 const int n=snprintf(outputBuffer,sizeof(outputBuffer),
  "I1,%lu,%lu,%lu,%u,%u,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%lu",
  (unsigned long)now,(unsigned long)imu.sampleMs,(unsigned long)imu.sequence,fresh?1:0,imu.identity,
  fresh?r.ax:bad,fresh?r.ay:bad,fresh?r.az:bad,fresh?r.gx:bad,fresh?r.gy:bad,fresh?r.gz:bad,
  fresh?r.temperature:bad,(unsigned long)imu.errors);
 publish(imuPublisher,outputMessage,n);
}
void publishStatus(){
 const uint32_t now=millis();
 if(now-lastStatus<500&&lastReportedFault==safety.fault)return;
 lastStatus=now;lastReportedFault=safety.fault;
 const auto &f=safety.first;const auto &o=f.observation;
 const int n=snprintf(outputBuffer,sizeof(outputBuffer),
  "S1,%lu,%lu,%u,%u,%u,%u,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%lu,%lu,%lu,%lu,%.5f,%.5f,%ld,%ld,%.5f,%.5f,%u,%u,%lu,%lu,%lu,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f",
  (unsigned long)now,(unsigned long)safety.token,(unsigned)safety.state,(unsigned)safety.fault,
  safety.calibrated?1:0,safety.healthy?1:0,(unsigned long)safety.session,(unsigned long)safety.rejected,
  (unsigned long)maximumServiceMs,(unsigned long)maximumSampleMs,(unsigned long)resetBits,
  (unsigned)f.code,f.detail,(unsigned)f.previous,(unsigned long)f.timeMs,(unsigned long)f.session,
  (unsigned long)f.sequence,(unsigned long)WDT.getTimeout(),f.leftTarget,f.rightTarget,
  (long)o.leftTicks,(long)o.rightTicks,o.leftSpeed,o.rightSpeed,o.leftPwm,o.rightPwm,
  (unsigned long)o.commandAge,(unsigned long)o.sensorAge,(unsigned long)o.sampleInterval,
  o.ax,o.ay,o.az,o.gx,o.gy,o.gz);
 publish(statusPublisher,outputMessage,n);
}
void setup(){
 const uint8_t pins[]={L_EN,R_EN,L_RPWM,L_LPWM,R_RPWM,R_LPWM};
 for(uint8_t pin:pins){digitalWrite(pin,LOW);pinMode(pin,OUTPUT);}
 analogWriteResolution(8);analogWrite(L_RPWM,0);analogWrite(L_LPWM,0);analogWrite(R_RPWM,0);analogWrite(R_LPWM,0);
 disableOutputs();safety.state=State::SELF_TEST;
 resetBits=((uint32_t)R_SYSTEM->RSTSR0<<24)|((uint32_t)R_SYSTEM->RSTSR2<<16)|R_SYSTEM->RSTSR1;
 pinMode(LA,INPUT_PULLUP);pinMode(LB,INPUT_PULLUP);pinMode(RA,INPUT_PULLUP);pinMode(RB,INPUT_PULLUP);
 attachInterrupt(digitalPinToInterrupt(LA),leftISR,RISING);attachInterrupt(digitalPinToInterrupt(RA),rightISR,RISING);
 // Best-effort cold-boot nonce, NOT cryptographic authentication or a guaranteed UUID.
 // Host must also generate a new random session for each connection.
 for(uint8_t i=0;i<32;++i)nonce=(nonce*1664525u+1013904223u)^(uint32_t)analogRead(A0)^micros();
 if(!nonce)nonce=1;
 Wire.begin();Wire.setClock(100000);Wire.setWireTimeout(3000,true);speedConfig.zeroMinMs=200;
 rmw_uros_set_custom_transport(true,NULL,usbOpen,usbClose,usbWrite,usbRead);
 lastControl=lastLeftEdge=lastRightEdge=millis();
 wdtOk=WDT.begin(2000)!=0;
 safety.state=State::UNCALIBRATED;
 if(!wdtOk)fault(Fault::WATCHDOG_INIT);
 else if(resetBits&3u)fault(Fault::WATCHDOG_RESET,(uint16_t)(resetBits&0xffff));
}
void loop(){
 serviceControl();
 if(!safety.connected){
  if(millis()-lastPing>=500){
   lastPing=millis();if(rmw_uros_ping_agent(30,1)==RMW_RET_OK&&!createEntities())destroyEntities();
  }
 }else{
  const rcl_ret_t result=rclc_executor_spin_some(&executor,RCL_MS_TO_NS(2));serviceControl();
  if(result!=RCL_RET_OK&&result!=RCL_RET_TIMEOUT){fault(Fault::AGENT_LOST);destroyEntities();}
  else{
   publishFeedback();serviceControl();publishImu();serviceControl();publishStatus();serviceControl();
   if(!safety.armed()&&safety.state!=State::CALIBRATING&&millis()-lastPing>=500){
    lastPing=millis();if(rmw_uros_ping_agent(30,1)!=RMW_RET_OK)destroyEntities();serviceControl();
   }
  }
 }
 // Only the main control path feeds WDT. A blocked communication/ISR cannot feed it.
 // Refresh after safety service; no interrupt or transport callback refreshes WDT.
 checkSafety();if(wdtOk)WDT.refresh();
 delay(1);
}
