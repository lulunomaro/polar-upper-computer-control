#include "module/tracker/angular_process_noise.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <array>
using namespace rmcs::angular_q_research;
int checks=0;
void require(bool pass,const char* label){++checks;if(!pass){std::fprintf(stderr,"FAIL %s\n",label);std::exit(1);}}
bool close(double a,double b){return std::abs(a-b)<=1e-13*std::max(1.,std::max(std::abs(a),std::abs(b)));}
int main(){
 require(angle_spectral_density_rad2_s>=0,"qtheta nonnegative");
 require(rate_spectral_density_rad2_s3>=0,"qomega nonnegative");
 auto zero=covariance(0); require(zero.aa==0&&zero.aw==0&&zero.ww==0,"dt zero angular Q");
 auto ref=covariance(reference_period_s);
 require(close(ref.aa,reference_angle_variance_rad2),"reference angle diagonal");
 require(close(ref.ww,reference_rate_variance_rad2_s2),"reference rate diagonal");
 require(close(ref.aw,.0025),"reference cross term declared");
 Covariance prev=zero;
 for(double dt:std::array{1e-9,.001,.0125,.025,1./36.,.05,.1,.1875,1.}){
  auto q=covariance(dt);
  require(std::isfinite(q.aa)&&std::isfinite(q.aw)&&std::isfinite(q.ww),"finite");
  require(q.aa>=0&&q.ww>=0&&q.aa*q.ww-q.aw*q.aw>=-1e-14,"PSD");
  require(q.aa>=prev.aa&&q.aw>=prev.aw&&q.ww>=prev.ww,"monotone coefficients");
  require(close(q.aa,angle_spectral_density_rad2_s*dt+rate_spectral_density_rad2_s3*std::pow(dt,3)/3),"angle unit formula");
  require(close(q.aw,rate_spectral_density_rad2_s3*dt*dt/2),"cross unit formula");
  require(close(q.ww,rate_spectral_density_rad2_s3*dt),"rate unit formula");
  prev=q;
 }
 for(auto pair:std::array{std::array{.0125,.0125},std::array{.025,.05},std::array{.001,.1875}}){
  auto a=covariance(pair[0]),b=covariance(pair[1]),q=covariance(pair[0]+pair[1]);auto t=pair[1];
  require(close(q.aa,a.aa+2*t*a.aw+t*t*a.ww+b.aa),"semigroup aa");
  require(close(q.aw,a.aw+t*a.ww+b.aw),"semigroup aw");
  require(close(q.ww,a.ww+b.ww),"semigroup ww");
 }
 auto small=covariance(1e-9);require(close(small.aa/1e-9,angle_spectral_density_rad2_s),"theta dt zero derivative");
 require(close(small.aw/(1e-9*1e-9),rate_spectral_density_rad2_s3/2),"cross dt zero second order");
 std::printf("PASS angular Q properties checks=%d, qtheta=%.17g rad^2/s qomega=%.17g rad^2/s^3\n",checks,angle_spectral_density_rad2_s,rate_spectral_density_rad2_s3);
}
