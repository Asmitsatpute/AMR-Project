#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>
namespace ros_base {
struct Command {
 uint32_t token=0,session=0,sequence=0;
 char *operation=nullptr;
 double values[8]={};uint8_t count=0;
 bool stop=false,hello=false;
};
inline bool unsignedWord(const char *text,uint32_t &out){
 if(!text||!*text)return false;
 for(const char *p=text;*p;++p)if(*p<'0'||*p>'9')return false;
 errno=0;char *end=nullptr;const unsigned long value=strtoul(text,&end,10);
 if(errno||*end||value>UINT32_MAX)return false;
 out=(uint32_t)value;return true;
}
// Destructive parser, called only on a validated bounded String buffer.
inline bool parse(char *text,Command &out){
 out=Command{};
 char *words[16],*save=nullptr;uint8_t count=0;
 char *part=strtok_r(text," \t\r\n",&save);
 while(part&&count<16){words[count++]=part;part=strtok_r(nullptr," \t\r\n",&save);}
 if(part||count==0)return false;
 if(count==1&&strcmp(words[0],"STOP")==0){out.stop=true;return true;}
 if(count<5||strcmp(words[0],"V1")||!unsignedWord(words[1],out.token)||
    !unsignedWord(words[2],out.session)||!unsignedWord(words[3],out.sequence))return false;
 out.operation=words[4];
 out.hello=strcmp(out.operation,"HELLO")==0;
 if(count-5>8)return false;
 out.count=count-5;
 for(uint8_t i=0;i<out.count;++i){
  char *end=nullptr;errno=0;out.values[i]=strtod(words[i+5],&end);
  if(errno||end==words[i+5]||*end||!isfinite(out.values[i]))return false;
 }
 return !out.hello||(out.sequence==0&&out.count==0);
}
}
