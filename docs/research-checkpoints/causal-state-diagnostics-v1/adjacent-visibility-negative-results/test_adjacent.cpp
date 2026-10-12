#include "module/tracker/adjacent_visibility_recovery.hpp"
#include <iostream>
#include <stdexcept>
using namespace rmcs::util;
int checks=0;
void check(bool x){++checks;if(!x)throw std::runtime_error("adjacent mechanism assertion "+std::to_string(checks));}
int main(){
 for(int n:{0,9,10,100}) for(int mask=0;mask<64;++mask){
  bool p=mask&1,a=mask&2,r=mask&4,s=mask&8,tr=mask&16,tc=mask&32;
  check(adjacent_recovery_eligible(n,p,a,r,s,tr,tc)==(n>=10&&p&&a&&r&&s&&tr&&!tc));
 }
 for(int a=0;a<4;++a)for(int b=0;b<4;++b)for(int mask=0;mask<32;++mask){
  std::array<bool,4> tried{};tried[b]=mask&1;bool lv=mask&2,rv=mask&4,lp=mask&8,rp=mask&16;
  check(adjacent_anchor_eligible(a,b,tried,lv,rv,lp,rp)==((b==(a+1)%4||b==(a+3)%4)&&!tried[b]&&!lv&&!rv&&lp&&rp));
 }
 for(int mask=0;mask<512;++mask){std::array<bool,9> x{};for(int i=0;i<9;++i)x[i]=mask&(1<<i);
  check(adjacent_posterior_eligible(x[0],x[1],x[2],x[3],x[4],x[5],x[6],x[7],x[8])==(mask==511));
 }
 using S=AssociationTrialScore;
 const std::array<S,4> tie{{{10,10},{5,5},{2,2},{2,2}}};check(adjacent_recovery_choice(tie,2,1)==1);
 const std::array<S,4> trade{{{10,10},{5,5},{1,3},{3,1}}};check(adjacent_recovery_choice(trade,2,1)==1);
 const std::array<S,4> new_best{{{10,10},{5,5},{2,2},{3,3}}};check(adjacent_recovery_choice(new_best,2,1)==2);
 const std::array<S,3> old_best{{{10,10},{2,2},{3,3}}};check(adjacent_recovery_choice(old_best,2,1)==1);
 const std::array<S,3> invalid{{{10,10},{2,2},{}}};check(adjacent_recovery_choice(invalid,2,1)==1);
 for(int a=0;a<4;++a){std::array<bool,4> tried{};tried[a]=true;int count=1;for(int b=0;b<4;++b)if(adjacent_anchor_eligible(a,b,tried,false,false,true,true)){++count;tried[b]=true;}check(count==3);check(!tried[(a+2)%4]);}
 std::cout<<"checks="<<checks<<" PASS\n";
}
