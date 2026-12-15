#pragma once
#include <Arduino.h>
#if !defined(ARDUINO_UNOR4_WIFI) || !defined(NO_USB)
#error "UnoR4PolledTx requires UNO R4 WiFi core UART-over-ESP32 USB mode (-DNO_USB)."
#endif
#if UART1_TX_PIN != 22 || UART1_RX_PIN != 23
#error "Board UART mapping changed; review SCI9 mapping before using polled TX."
#endif

namespace ros_base {
// UNO R4 WiFi Serial is UART1 on P109/P110, SCI9. Serial.begin still owns
// baud/pin configuration and RX interrupts. ONLY this class owns TX after begin.
// Do not call Serial.write/flush/write_raw, or start another SCI9 TX owner.
// No installed core or middleware files are patched.
class UnoR4PolledTx {
 public:
#if defined(AMR_ZERO_OUTPUT_DIAGNOSTICS)
 bool forceReadyTimeout=false,forceCompleteTimeout=false;
 void clearInjection(){forceReadyTimeout=forceCompleteTimeout=false;}
#endif
 bool prepare(){
  // Preserve RE/RIE (core RX). Disable TX callbacks, enable transmitter.
  // Core FSP TX is never invoked, so no source pointer/callback is pending.
  R_SCI9->SCR_b.TIE=0;R_SCI9->SCR_b.TEIE=0;R_SCI9->SCR_b.TE=1;
  return enabled();
 }
 bool enabled()const{return R_SCI9->SCR_b.TE!=0;}
 bool ready()const{
#if defined(AMR_ZERO_OUTPUT_DIAGNOSTICS)
  if(forceReadyTimeout)return false;
#endif
  return R_SCI9->SSR_b.TDRE!=0&&R_SCI9->SSR_b.TEND!=0;
 }
 bool complete()const{
#if defined(AMR_ZERO_OUTPUT_DIAGNOSTICS)
  if(forceCompleteTimeout)return false;
#endif
  return R_SCI9->SSR_b.TEND!=0;
 }
 void put(uint8_t byte){R_SCI9->TDR=byte;}
 void relax(){__NOP();}
 void stop(){R_SCI9->SCR_b.TIE=0;R_SCI9->SCR_b.TEIE=0;R_SCI9->SCR_b.TE=0;}
};
struct MicrosClock {uint32_t now()const{return micros();}};
}
