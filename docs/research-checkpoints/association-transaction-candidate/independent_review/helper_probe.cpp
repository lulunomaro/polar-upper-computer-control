#include "module/tracker/association_transaction.hpp"
#include <iomanip>
#include <iostream>
int main(){
    using V=Eigen::Matrix<double,11,1>;using M=Eigen::Matrix<double,11,11>;
    int n=0;std::cin>>n;std::cout<<std::setprecision(17);
    for(int k=0;k<n;++k){V a,b;M p;for(int i=0;i<11;++i)std::cin>>a[i];for(int i=0;i<11;++i)std::cin>>b[i];for(int i=0;i<11;++i)for(int j=0;j<11;++j)std::cin>>p(i,j);auto c=rmcs::util::association_motion_cost(a,b,p);if(c)std::cout<<*c;else std::cout<<"null";std::cout<<'\n';}
}
