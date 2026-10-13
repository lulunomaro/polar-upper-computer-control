#include "module/tracker/association_transaction.hpp"
#include <iostream>
#include <vector>
int main(){int n;std::cin>>n;for(int k=0;k<n;++k){int m;std::cin>>m;std::vector<rmcs::util::AssociationTrialScore>s(m);for(auto& a:s)std::cin>>a.fit>>a.motion;auto r=rmcs::util::unique_association_dominator(s);std::cout<<(r?static_cast<int>(*r):-1)<<'\n';}}
