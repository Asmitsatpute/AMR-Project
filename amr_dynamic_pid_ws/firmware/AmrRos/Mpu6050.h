#pragma once
#include <stdint.h>
#include <stddef.h>

// Raw sensor-frame values: no gyro-bias removal, gravity removal or orientation.
struct ImuReading {
  double ax=0,ay=0,az=0,gx=0,gy=0,gz=0,temperature=0;
};
inline int16_t imuSignedWord(const uint8_t *p){
  const uint16_t word=((uint16_t)p[0]<<8)|p[1];
  return (int16_t)(word>=32768?(int32_t)word-65536:word);
}
// Retain original API name; identity selects the documented temperature scale.
inline ImuReading decodeMpu6050(const uint8_t *bytes,uint8_t identity=0x68){
  constexpr double accelScale=9.80665/16384.0;
  constexpr double gyroScale=0.017453292519943295/131.0;
  ImuReading r;
  r.ax=imuSignedWord(bytes)*accelScale;
  r.ay=imuSignedWord(bytes+2)*accelScale;
  r.az=imuSignedWord(bytes+4)*accelScale;
  r.temperature=identity==0x70?imuSignedWord(bytes+6)/333.87+21.0:
                               imuSignedWord(bytes+6)/340.0+36.53;
  r.gx=imuSignedWord(bytes+8)*gyroScale;
  r.gy=imuSignedWord(bytes+10)*gyroScale;
  r.gz=imuSignedWord(bytes+12)*gyroScale;
  return r;
}

// Bus template allows host tests without Arduino/Wire. Caller sets an I2C
// timeout before use. No loops waiting indefinitely, no delays or serial I/O.
// Configure one register per poll to bound each poll to at most two transfers.
template<class Bus> class Mpu6050Reader {
 public:
  explicit Mpu6050Reader(Bus &bus):bus_(bus){}
  bool ready=false,valid=false;
  uint8_t address=0,identity=0;
  uint32_t sampleMs=0,errors=0,sequence=0;
  ImuReading reading;

  void poll(uint32_t now,bool allowProbe){
    if(!ready){
      valid=false;
      if(!allowProbe)return; // Never initialize/reprobe an absent IMU while armed.
      if(stage_==0){
        if(probed_&&now-lastProbe_<1000)return;
        probed_=true;lastProbe_=now;
        address=nextAddress_;nextAddress_=nextAddress_==0x68?0x69:0x68;
        identity=0;
        if(!readRegister(0x75,&identity,1)||(identity!=0x68&&identity!=0x70)){
          ++errors;address=0;return;
        }
        stage_=1;
      }else if(stage_==1){
        if(!writeRegister(0x6b,0x01)){failed(now);return;}
        wakeAt_=now;stage_=2; // PLL X gyro reference, wake from sleep.
      }else if(stage_==2){
        if(now-wakeAt_<100)return;
        if(!writeRegister(0x1a,0x03)){failed(now);return;} // DLPF ~42/44Hz.
        stage_=3;
      }else if(stage_==3){
        if(!writeRegister(0x19,19)){failed(now);return;} // 1kHz /20 =50Hz.
        stage_=4;
      }else if(stage_==4){
        if(!writeRegister(0x1b,0)){failed(now);return;} // +/-250 degrees/s.
        stage_=5;
      }else if(stage_==5){
        if(!writeRegister(0x1c,0)){failed(now);return;} // +/-2g, same sensitivity.
        stage_=6;
      }else if(stage_==6){
        if(identity==0x70&&!writeRegister(0x1d,0x03)){failed(now);return;}
        // MPU6500 ACCEL_CONFIG2: enable accelerometer DLPF, ~41Hz.
        // MPU6050 has no such register; do NOT write it on identity0x68.
        stage_=7;
      }else{
        if(!writeRegister(0x6c,0)){failed(now);return;} // Enable all accel/gyro axes.
        ready=true;stage_=0;lastRead_=now;
      }
      return;
    }
    if(now-lastRead_<20)return;
    lastRead_=now;
    uint8_t raw[14];
    if(!readRegister(0x3b,raw,sizeof(raw))){failed(now);return;}
    reading=decodeMpu6050(raw,identity);sampleMs=now;valid=true;++sequence;
  }
 private:
  Bus &bus_;
  uint8_t stage_=0,nextAddress_=0x68;
  bool probed_=false;
  uint32_t lastProbe_=0,wakeAt_=0,lastRead_=0;
  void failed(uint32_t now){++errors;ready=false;valid=false;stage_=0;lastProbe_=now;probed_=true;}
  bool writeRegister(uint8_t reg,uint8_t value){
    bus_.beginTransmission(address);bus_.write(reg);bus_.write(value);
    return bus_.endTransmission(true)==0;
  }
  bool readRegister(uint8_t reg,uint8_t *output,size_t size){
    bus_.beginTransmission(address);bus_.write(reg);
    if(bus_.endTransmission(false)!=0)return false;
    const size_t got=bus_.requestFrom(address,size,true);
    if(got!=size){while(bus_.available()>0)bus_.read();return false;}
    for(size_t i=0;i<size;++i){
      if(bus_.available()<=0)return false;
      const int value=bus_.read();if(value<0)return false;output[i]=(uint8_t)value;
    }
    return true;
  }
};
