#include <eigen3/Eigen/Core>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
using M=Eigen::Matrix<double,11,11>;
int main(){
 M original=M::Identity();original(0,1)=1.;original(1,0)=1.+8.*std::numeric_limits<double>::epsilon();
 M live=original;live=0.5*(live+live.transpose());
 M expected=(0.5*(original+original.transpose())).eval();
 M fixed=original;fixed=(0.5*(fixed+fixed.transpose())).eval();
 const double bad=(live-live.transpose()).cwiseAbs().maxCoeff();
 const double good=(fixed-fixed.transpose()).cwiseAbs().maxCoeff();
 std::cout<<std::setprecision(17)<<"old_01="<<live(0,1)<<" old_10="<<live(1,0)<<" expected="<<expected(0,1)<<" old_asym="<<bad<<" fixed_asym="<<good<<"\n";
 if(!(bad>0 && good==0 && fixed==expected))return 1;
 std::cout<<"PASS minimal 11x11 self-transpose alias counterexample; eval temporary fixes exact symmetry\n";
}
