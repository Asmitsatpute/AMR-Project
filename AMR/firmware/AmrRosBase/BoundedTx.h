#pragma once
#include <stdint.h>
#include <stddef.h>

namespace ros_base {
// Every wait is bounded by BOTH a clock deadline and a finite poll count.
// Poll bound still works if SysTick/micros stops advancing after an IRQ failure.
enum class TxError:uint8_t { NONE=0,INVALID_BUFFER=1,DISABLED=2,READY_TIMEOUT=3,
 COMPLETE_TIMEOUT=4,FRAME_TIMEOUT=5,POLL_LIMIT=6,LATCHED=7 };
struct TxResult {size_t completed=0;TxError error=TxError::NONE;};
constexpr uint32_t TX_BYTE_US=1000,TX_FRAME_US=200000,TX_MAX_POLLS=4096;

template<class Port,class Clock> TxError waitTx(Port &port,Clock &clock,uint32_t frameStart,bool completion){
 const uint32_t start=clock.now();
 for(uint32_t poll=0;poll<TX_MAX_POLLS;++poll){
  if(!port.enabled())return TxError::DISABLED;
  const uint32_t now=clock.now();
  if(now-frameStart>=TX_FRAME_US)return TxError::FRAME_TIMEOUT;
  if(now-start>=TX_BYTE_US)return completion?TxError::COMPLETE_TIMEOUT:TxError::READY_TIMEOUT;
  if(completion?port.complete():port.ready())return TxError::NONE;
  port.relax();
 }
 return TxError::POLL_LIMIT;
}

template<class Port,class Clock,class Service>
TxResult boundedTransmit(Port &port,Clock &clock,const uint8_t *bytes,size_t length,Service service){
 TxResult result;
 if(!bytes&&length){result.error=TxError::INVALID_BUFFER;return result;}
 const uint32_t frameStart=clock.now();
 for(size_t i=0;i<length;++i){
  result.error=waitTx(port,clock,frameStart,false);
  if(result.error!=TxError::NONE)return result;
  port.put(bytes[i]);
  // Wait for the LAST BIT, not merely buffer-empty. Never depend on a TX IRQ.
  result.error=waitTx(port,clock,frameStart,true);
  if(result.error!=TxError::NONE)return result;
  ++result.completed;
  // No ROS calls from service: sensor/control/safety only; never feed WDT here.
  if((result.completed&7u)==0)service();
 }
 return result;
}
}
