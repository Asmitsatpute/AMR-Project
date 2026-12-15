#include "firmware/AmrCal/AmrCal.ino"
void send(const char*s){Serial.in=s;while(Serial.available())loop();}
void off(){assert(!running);for(int i=6;i<=11;++i)assert(!pins[i]);}
int main(){setup();off();send("CAL F 12\n");off();clockMs=1001;
for(auto s:{"V 1200 1200\n","W 100 -100\n","CAL L 26\n","CAL F 00\n","CAL R 20x\n","CAL X 12\n"}){send(s);off();}
send("CAL F 12\n");assert(running&&pins[6]==12&&pins[11]==12);clockMs+=350;loop();off();send("CAL F 12\n");off();clockMs+=1100;
send("CAL L 25\n");assert(pins[9]==25&&pins[11]==25);leftTicks-=3;rightTicks+=3;loop();off();assert(std::string(result)=="BOTH");clockMs+=1100;
send("CAL R 08\n");assert(pins[6]==8&&pins[10]==8);leftTicks+=6;loop();off();assert(std::string(result)=="LIMIT");clockMs+=1100;
send("CAL F 10\n");leftTicks--;loop();off();assert(std::string(result)=="SIGN");clockMs+=1100;
send("CAL F 10\n");send("!\n");off();assert(std::string(result)=="ABORT");send("?\n");puts(Serial.out.c_str());puts("PASS");}
