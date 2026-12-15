#include "firmware/AmrGround/Ground.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
int main(){
  for(auto cmd:{"B F 40 40","B L 41 41","B R 40 35","B L 40 40x"}){
    Ground g;assert(!g.arm(cmd,strlen(cmd),0));
  }
  for(auto cmd:{"B L 40 40","B R 40 40","G L 40 40"}){
    Ground g;assert(g.arm(cmd,9,0));
    assert(g.balanced==(cmd[0]=='B'));
    for(int lead=-5;lead<=5;++lead){
      int l=g.left*g.output(g.left,lead,0), r=g.right*g.output(g.right,-lead,0);
      assert(l>=35 && l<=40 && r>=35 && r<=40);
      assert((l<40)==(g.balanced && lead>1));
      assert((r<40)==(g.balanced && lead< -1));
    }
    assert(!strcmp(g.check(20,6*g.left,0,0,true),"UNEVEN"));
  }
  puts("PASS turn-only command, signed side trim, ceiling, deadband, original mode, imbalance trip");
}
