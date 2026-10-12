#include "module/tracker/association_transaction.hpp"
#include <array>
#include <iostream>
#include <stdexcept>
#include <numbers>

using namespace rmcs::util;
int assertions=0;
auto check(bool ok,const char* text)->void { ++assertions; if(!ok)throw std::runtime_error(text); }
int main(){try{
    check(!association_prior_eligible(9,true), "immature prior remains ineligible");
    check(!association_prior_eligible(10,false), "mature inconsistent prior remains ineligible");
    check(association_prior_eligible(10,true), "mature consistent prior eligible");
    check(!association_prior_eligible(1000,false), "age cannot repair inconsistent prior");
    using Score=AssociationTrialScore;
    const std::array<Score,1> one{{{4,5}}};
    check(!unique_association_dominator(one),"original only");
    const std::array<Score,2> dominates{{{4,5},{3,4}}};
    check(unique_association_dominator(dominates)==1,"strict improvement both costs selects alternate");
    const std::array<Score,2> fit_only{{{4,5},{3,6}}};
    const std::array<Score,2> motion_only{{{4,5},{5,4}}};
    check(!unique_association_dominator(fit_only),"fit alone cannot select");
    check(!unique_association_dominator(motion_only),"motion alone cannot select");
    const std::array<Score,3> ambiguous{{{4,5},{2,4},{3,2}}};
    check(!unique_association_dominator(ambiguous),"incomparable alternatives preserve original");
    const std::array<Score,3> all{{{4,5},{2,4},{1,2}}};
    check(unique_association_dominator(all)==2,"unique alternative beats all qualifying trials");
    const std::array<Score,3> ties{{{4,5},{2,2},{2,2}}};
    check(!unique_association_dominator(ties),"exact alternative tie preserves original");
    const std::array<Score,2> original_tie{{{4,5},{4,4}}};
    check(!unique_association_dominator(original_tie),"one equal cost preserves original");
    for(double invalid:{-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}){
        const std::array<Score,2> a{{{4,5},{invalid,1}}};
        const std::array<Score,2> b{{{invalid,5},{1,1}}};
        check(!unique_association_dominator(a),"invalid alternate score ineligible");
        check(!unique_association_dominator(b),"invalid original score abstains");
    }
    Eigen::Matrix<double,11,1> prior=Eigen::Matrix<double,11,1>::Zero(),post=prior;
    Eigen::Matrix<double,11,11> P=Eigen::Matrix<double,11,11>::Identity();
    post[4]=3.;
    check(std::abs(*association_motion_cost(prior,post,P)-9.)<1e-12,"prior covariance quadratic cost");
    P(4,4)=9.;
    check(std::abs(*association_motion_cost(prior,post,P)-1.)<1e-12,"larger uncertainty allows larger motion");
    post=prior;prior[6]=std::numbers::pi-.01;post[6]=-std::numbers::pi+.01;
    check(std::abs(*association_motion_cost(prior,post,P)-.0004)<1e-12,"orientation wraps shortest angular delta");
    P(0,0)=0.;check(!association_motion_cost(prior,post,P),"singular covariance abstains");
    P(0,0)=-1.;check(!association_motion_cost(prior,post,P),"indefinite covariance abstains");
    P(0,0)=1e-20;check(!association_motion_cost(prior,post,P),"machine-ill-conditioned covariance abstains");
    P.setIdentity();P(0,0)=std::numeric_limits<double>::quiet_NaN();
    check(!association_motion_cost(prior,post,P),"nonfinite covariance abstains");
    P.setIdentity();post[0]=std::numeric_limits<double>::infinity();
    check(!association_motion_cost(prior,post,P),"nonfinite posterior abstains");
    Eigen::Matrix<double,11,11> L=Eigen::Matrix<double,11,11>::Zero();
    Eigen::Matrix<double,11,1> v;
    for(int i=0;i<11;++i){L(i,i)=1.+.1*i;v[i]=.01*(i+1);for(int j=0;j<i;++j)L(i,j)=.03*(i-j);}
    prior.setZero();post=L*v;P=L*L.transpose();
    check(std::abs(*association_motion_cost(prior,post,P)-v.squaredNorm())<1e-12,"complete correlated covariance metric");
    P(0,1)+=.001;check(!association_motion_cost(prior,post,P),"material asymmetry cannot be silently repaired");
    P=Eigen::Matrix<double,11,11>::Identity()*1e-20;P(0,1)=1e-16;P(1,0)=-1e-16;
    check(!association_motion_cost(prior,post,P),"tiny covariance cannot hide large relative asymmetry");
    const Eigen::Vector2d pixel(300,400);const Eigen::Vector3d front(2,0,0),back(-2,0,0),zero(0,0,0);
    check(valid_association_projection(front,front,pixel,pixel),"front finite projection eligible");
    check(!valid_association_projection(front,back,pixel,pixel),"behind-camera endpoint ineligible");
    check(!valid_association_projection(zero,front,pixel,pixel),"zero-depth endpoint ineligible");
    check(!valid_association_projection(front,front,Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(),0),pixel),"nonfinite pixel ineligible");
    std::cout<<"PASS association transaction checks="<<assertions<<'\n';
}catch(const std::exception& e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
