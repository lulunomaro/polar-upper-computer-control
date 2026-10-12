#include "module/tracker/causal_audit_state.hpp"
#include <cstdlib>
#include <iostream>
using namespace rmcs::audit;
void require(bool ok){if(!ok)std::abort();}
int main(){
 State live;live.instance=new_instance();require(live.instance!=0);live.initialized();require(live.basis==1);
 auto prior=live;prior.trial=true;auto a=prior,b=prior;
 a.initialized();a.reason="reinit_no_associated_complete_armor";
 require(live.basis==1 && live.commits==0); // Discard a; live identity unchanged.
 live=b;live.committed();require(live.basis==1 && live.commits==1 && !live.trial);
 prior=live;prior.trial=true;a=prior;a.initialized();live=a;live.committed();
 require(live.basis==2 && live.commits==2 && !live.trial); // Committed rebuild only.
 auto failed=live;failed.trial=true; // A failed init does not call initialized().
 require(failed.basis==live.basis); // Caller may discard model; no invented successful reset.
 const auto clone=live;require(clone.instance==live.instance && clone.basis==live.basis);
 auto fresh=State{};fresh.instance=new_instance();require(fresh.instance>live.instance);
 State full;full.basis=UINT64_MAX;full.initialized();require(!full.valid && full.basis==UINT64_MAX);
 State commits;commits.commits=UINT64_MAX;commits.committed();require(!commits.valid);
 int exit_calls=0;{const auto guard=OnExit{[&]{++exit_calls;}};}require(exit_calls==1);
 std::cout<<"PASS: initial/reinitialization, discarded-trial rollback, chosen commit, failed-init identity, clone, recreation, overflow, scope-exit\n";
}
