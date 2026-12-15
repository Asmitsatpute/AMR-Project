#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <limits.h>
#include <stdio.h>
#include <vector>
#include <string>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define RISING 3
#define A0 14
#define ARDUINO_UNOR4_WIFI 1
#define NO_USB 1
#define UART1_TX_PIN 22
#define UART1_RX_PIN 23
inline void __NOP(){}
struct SciMock {
 struct {uint8_t TIE=0,TEIE=0,TE=1;} SCR_b;
 struct {uint8_t TDRE=1,TEND=1;} SSR_b;
 struct Data {
  std::vector<uint8_t> bytes;
  void operator=(uint8_t value){bytes.push_back(value);}
 } TDR;
};
inline SciMock sciMock;
#define R_SCI9 (&sciMock)
inline uint32_t fakeMs=0;
inline int levels[32]={},pwms[32]={};
inline uint32_t millis(){return fakeMs;}
inline uint32_t micros(){return fakeMs*1000;}
inline void delay(int n){fakeMs+=n;}
inline void digitalWrite(int p,int v){levels[p]=v;}
inline int digitalRead(int p){return levels[p];}
inline void pinMode(int,int){}
inline int analogRead(int){return 17;}
inline void analogWrite(int p,int v){pwms[p]=v;}
inline void analogWriteResolution(int){}
inline int digitalPinToInterrupt(int p){return p;}
inline void attachInterrupt(int,void (*)(),int){}
inline void noInterrupts(){}
inline void interrupts(){}
struct SerialMock {void begin(int){}int available(){return 0;}int read(){return -1;}int write(uint8_t){return 1;}};
inline SerialMock Serial;
struct SystemMock {uint8_t RSTSR0=0,RSTSR2=0;uint16_t RSTSR1=0;};
inline SystemMock systemMock;
#define R_SYSTEM (&systemMock)
struct WdtMock {int refreshed=0;int begin(int){return 1;}int getTimeout(){return 2048;}void refresh(){++refreshed;}};
inline WdtMock WDT;
class TwoWire {
 std::vector<uint8_t> tx;uint8_t reg=0;size_t index=0,size=0;
 public:
 bool failed=false;
 void begin(){}void setClock(int){}void setWireTimeout(int,bool){}
 void beginTransmission(uint8_t){tx.clear();}
 void write(uint8_t v){tx.push_back(v);}
 int endTransmission(bool){if(failed)return 2;reg=tx[0];return 0;}
 size_t requestFrom(uint8_t,size_t n,bool){index=0;size=failed?0:n;return size;}
 int available(){return (int)(size-index);}
 int read(){
  if(index>=size)return -1;
  if(reg==0x75){++index;return 0x70;}
  const uint8_t raw[14]={0,0,0,0,0x40,0,0,0,0,0,0,0,0,0};return raw[index++];
 }
};
inline TwoWire Wire;
struct uxrCustomTransport {};
struct rcl_allocator_t{};
struct rcl_node_t{};struct rcl_publisher_t{};struct rcl_subscription_t{};struct rclc_executor_t{};
struct rclc_support_t{int context=0;};
struct StringData {char *data=nullptr;size_t size=0,capacity=0;};
struct std_msgs__msg__String{StringData data;};
using rcl_ret_t=int;
constexpr int RCL_RET_OK=0,RCL_RET_TIMEOUT=1,RMW_RET_OK=0;
constexpr int RMW_QOS_POLICY_HISTORY_KEEP_LAST=0,RMW_QOS_POLICY_DURABILITY_VOLATILE=0,ON_NEW_DATA=0;
struct rmw_qos_profile_t{int history=0,depth=1,durability=0;};
inline rmw_qos_profile_t rmw_qos_profile_sensor_data;
#define RCL_MS_TO_NS(n) (n)
#define ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(a,b,c,d) mockType
inline void *mockType(){return nullptr;}
template<class... A> inline void rmw_uros_set_custom_transport(A...){}
inline int rmw_uros_ping_agent(int,int){return 0;}
inline void rmw_uros_set_context_entity_destroy_session_timeout(int,int){}
inline int rcl_context_get_rmw_context(int*){return 0;}
inline rcl_allocator_t rcl_get_default_allocator(){return {};}
inline rcl_node_t rcl_get_zero_initialized_node(){return {};}
inline rcl_publisher_t rcl_get_zero_initialized_publisher(){return {};}
inline rcl_subscription_t rcl_get_zero_initialized_subscription(){return {};}
inline rclc_executor_t rclc_executor_get_zero_initialized_executor(){return {};}
#define MOCK_OK(name) template<class... A> inline int name(A...){return 0;}
MOCK_OK(rclc_executor_fini)
MOCK_OK(rcl_subscription_fini)
MOCK_OK(rcl_publisher_fini)
MOCK_OK(rcl_node_fini)
MOCK_OK(rclc_support_fini)
MOCK_OK(rclc_support_init)
MOCK_OK(rclc_node_init_default)
MOCK_OK(rclc_publisher_init_best_effort)
MOCK_OK(rclc_subscription_init)
MOCK_OK(rclc_executor_init)
MOCK_OK(rclc_executor_add_subscription)
MOCK_OK(rclc_executor_prepare)
MOCK_OK(rclc_executor_spin_some)
inline std::vector<std::string> publications;
inline int rcl_publish(rcl_publisher_t*,std_msgs__msg__String *m,void*){
 publications.emplace_back(m->data.data,m->data.size);return 0;
}
