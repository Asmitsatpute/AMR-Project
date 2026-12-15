#include "../Mpu6050.h"
#include <assert.h>
#include <math.h>
#include <deque>
#include <vector>
#include <stdio.h>
struct FakeWire {
  uint8_t device=0x68,selected=0,reg=0,identity=0x68;
  bool fail=false,shortRead=false;
  int transfers=0;
  uint8_t raw[14]={};
  std::vector<uint8_t> tx;
  std::vector<uint8_t> writtenRegisters;
  std::deque<int> rx;
  void beginTransmission(uint8_t address){selected=address;tx.clear();}
  size_t write(uint8_t value){tx.push_back(value);return 1;}
  uint8_t endTransmission(bool){++transfers;if(fail||selected!=device)return 2;reg=tx[0];if(tx.size()==2)writtenRegisters.push_back(reg);return 0;}
  size_t requestFrom(uint8_t,size_t n,bool){
    ++transfers;rx.clear();
    if(shortRead)return 0;
    for(size_t i=0;i<n;++i)rx.push_back(reg==0x75?identity:raw[i]);
    return n;
  }
  int available(){return rx.size();}
  int read(){int value=rx.front();rx.pop_front();return value;}
};
void initialized(Mpu6050Reader<FakeWire> &imu,uint32_t base=0){
  imu.poll(base,true);imu.poll(base+1,true);imu.poll(base+101,true);
  imu.poll(base+102,true);imu.poll(base+103,true);imu.poll(base+104,true);
  imu.poll(base+105,true);imu.poll(base+106,true);
}
int main(){
  uint8_t raw[14]={0,0,0xc0,0,0x40,0,0,0,0,0x83,0xff,0x7d,0,0};
  auto r=decodeMpu6050(raw);
  assert(r.ax==0&&fabs(r.ay+9.80665)<1e-9&&fabs(r.az-9.80665)<1e-9);
  assert(fabs(r.gx-0.017453292519943295)<1e-10);
  assert(fabs(r.gy+0.017453292519943295)<1e-10);
  assert(r.temperature==36.53);
  uint8_t minimum[2]={0x80,0};assert(imuSignedWord(minimum)==-32768);
  FakeWire bus;bus.raw[4]=0x40;Mpu6050Reader<FakeWire> imu(bus);
  imu.poll(0,false);assert(bus.transfers==0&&!imu.valid);
  initialized(imu);assert(imu.ready&&!imu.valid);
  imu.poll(126,false);assert(imu.valid&&imu.sequence==1&&imu.sampleMs==126);
  assert(fabs(imu.reading.az-9.80665)<1e-9);
  int previous=bus.transfers;imu.poll(127,false);assert(bus.transfers==previous);
  bus.shortRead=true;imu.poll(146,false);assert(!imu.ready&&!imu.valid&&imu.errors==1);
  previous=bus.transfers;imu.poll(3000,false);assert(bus.transfers==previous); // No reprobe while armed.
  bus.shortRead=false;bus.device=0x69;initialized(imu,3000);assert(imu.ready&&imu.address==0x69);
  imu.poll(3126,false);assert(imu.valid&&imu.sequence==2);
  FakeWire absent;absent.fail=true;Mpu6050Reader<FakeWire> missing(absent);
  missing.poll(0,true);assert(missing.errors==1&&!missing.valid);
  previous=absent.transfers;missing.poll(999,true);assert(absent.transfers==previous);
  missing.poll(1000,true);assert(missing.errors==2);
  FakeWire wrong;wrong.identity=0x71;Mpu6050Reader<FakeWire> other(wrong);
  other.poll(0,true);assert(!other.ready&&other.errors==1);
  FakeWire wrapped;Mpu6050Reader<FakeWire> wrap(wrapped);
  initialized(wrap,0xffffff80u);assert(wrap.ready);
  wrap.poll(0xffffff80u+126u,false);assert(wrap.valid);
  FakeWire compatible;compatible.identity=0x70;compatible.raw[4]=0x40;
  Mpu6050Reader<FakeWire> mpu6500(compatible);
  initialized(mpu6500);assert(mpu6500.ready&&mpu6500.identity==0x70);
  mpu6500.poll(126,false);assert(mpu6500.valid);
  assert(mpu6500.reading.temperature==21.0);
  assert(fabs(mpu6500.reading.az-9.80665)<1e-9);
  bool accel2=false;
  for(uint8_t reg:compatible.writtenRegisters)if(reg==0x1d)accel2=true;
  assert(accel2);
  for(uint8_t reg:bus.writtenRegisters)assert(reg!=0x1d);
  uint8_t warm[14]={};warm[6]=0x0d;warm[7]=0x0a; // raw3338
  assert(fabs(decodeMpu6050(warm,0x70).temperature-(3338/333.87+21))<1e-9);
  puts("PASS: MPU scale/sign, identity/address detection, nonblocking init, sample rate, missing/short reads, armed reprobe suppression, wrap");
}
