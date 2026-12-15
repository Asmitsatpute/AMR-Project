#include "../BoundedTx.h"
#include <cassert>
#include <cstdio>
#include <vector>
using namespace ros_base;
struct Clock {uint32_t us=0;uint32_t now()const{return us;}};
struct Port {
 explicit Port(Clock &c):clock(c){}
 Clock &clock;bool on=true,stuckReady=false,stuckComplete=false,frozen=false;
 uint32_t began=0,spins=0;bool writing=false;std::vector<uint8_t> bytes;
 bool enabled()const{return on;}
 bool ready()const{return !stuckReady&&(!writing||clock.us-began>=90);}
 bool complete()const{return !stuckComplete&&clock.us-began>=90;}
 void put(uint8_t byte){bytes.push_back(byte);began=clock.us;writing=true;}
 void relax(){++spins;if(!frozen)clock.us+=10;}
};
int main(){
 Clock c;Port p{c};unsigned serviced=0;
 std::vector<uint8_t> input;
 for(unsigned i=0;i<513;++i)input.push_back((uint8_t)i);
 auto r=boundedTransmit(p,c,input.data(),input.size(),[&](){++serviced;});
 assert(r.error==TxError::NONE&&r.completed==513&&p.bytes==input&&serviced==64);
 // Hardware completion works without any FSP callback/IRQ flag dependency.
 Clock c2;Port p2{c2};p2.stuckReady=true;
 r=boundedTransmit(p2,c2,input.data(),1,[](){});
 assert(r.error==TxError::READY_TIMEOUT&&r.completed==0&&p2.bytes.empty()&&c2.us==TX_BYTE_US);
 Clock c3;Port p3{c3};p3.stuckComplete=true;
 r=boundedTransmit(p3,c3,input.data(),2,[](){});
 assert(r.error==TxError::COMPLETE_TIMEOUT&&r.completed==0&&p3.bytes.size()==1&&c3.us==TX_BYTE_US);
 Clock c4;Port p4{c4};p4.stuckReady=true;p4.frozen=true;
 r=boundedTransmit(p4,c4,input.data(),1,[](){});
 assert(r.error==TxError::POLL_LIMIT&&p4.spins==TX_MAX_POLLS&&c4.us==0);
 Clock c5;Port p5{c5};p5.stuckComplete=true;p5.frozen=true;
 r=boundedTransmit(p5,c5,input.data(),1,[](){});
 assert(r.error==TxError::POLL_LIMIT&&p5.spins==TX_MAX_POLLS);
 Clock c6;Port p6{c6};p6.on=false;
 r=boundedTransmit(p6,c6,input.data(),1,[](){});assert(r.error==TxError::DISABLED&&p6.bytes.empty());
 Clock cw;cw.us=0xffffffc0u;Port pw{cw};
 r=boundedTransmit(pw,cw,input.data(),2,[](){});assert(r.error==TxError::NONE&&r.completed==2);
 std::vector<uint8_t> huge(3000,0x7e);Clock cl;Port pl{cl};
 r=boundedTransmit(pl,cl,huge.data(),huge.size(),[](){});
 assert(r.error==TxError::FRAME_TIMEOUT&&r.completed<huge.size()&&cl.us==TX_FRAME_US);
 Clock cn;Port pn{cn};r=boundedTransmit(pn,cn,nullptr,1,[](){});assert(r.error==TxError::INVALID_BUFFER);
 r=boundedTransmit(pn,cn,nullptr,0,[](){});assert(r.error==TxError::NONE&&r.completed==0);
 puts("PASS: exact byte stream/chunk endings, IRQ-independent completion, ready/completion deadlines, frozen-clock poll bound, disabled UART, timer wrap, frame budget, null bounds");
}
