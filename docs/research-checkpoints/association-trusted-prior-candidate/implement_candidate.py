from pathlib import Path
import json,hashlib
r=Path(__file__).resolve().parent;old=r.parent/'association-transaction-candidate'
robot=(old/'source/module/tracker/model/robot.cpp').read_text();expected='48ee47e5ce1d9e69a115f34a2832c4eb27c73a957d4b6fab6576358237a21959'
assert hashlib.sha256(robot.encode()).hexdigest()==expected
needle='original_result && records[0].regular_update && prior.update_count >= 10'
assert robot.count(needle)==1
robot=robot.replace(needle,'original_result && records[0].regular_update\n            && util::association_prior_eligible(prior.update_count, prior.correction_consistent)')
needle=r'        std::fprintf(stderr,"],\"suggested\":%zu,\"R\":%.17g,\"prior_covariance\":[",suggested,config.noise_observation);'
assert robot.count(needle)==1
replacement=r'        std::fprintf(stderr,"],\"prior_consistent\":%s,\"suggested\":%zu,\"R\":%.17g,\"prior_covariance\":[",prior.correction_consistent?"true":"false",suggested,config.noise_observation);'
robot=robot.replace(needle,replacement)
helper=(old/'source/module/tracker/association_transaction.hpp').read_text()
needle='namespace rmcs::util {'
helper=helper.replace(needle,needle+'\n\ninline auto association_prior_eligible(std::size_t update_count, bool last_correction_consistent) noexcept -> bool {\n    return update_count >= 10 && last_correction_consistent;\n}')
test=(old/'tests/association_transaction_test.cpp').read_text();needle='int main(){try{';assert test.count(needle)==1
test=test.replace(needle,needle+'\n    check(!association_prior_eligible(9,true), "immature prior remains ineligible");\n    check(!association_prior_eligible(10,false), "mature inconsistent prior remains ineligible");\n    check(association_prior_eligible(10,true), "mature consistent prior eligible");\n    check(!association_prior_eligible(1000,false), "age cannot repair inconsistent prior");')
for path,content in [('source/module/tracker/model/robot.cpp',robot),('source/module/tracker/association_transaction.hpp',helper),('tests/association_transaction_test.cpp',test)]: (r/path).write_text(content)
(r/'INITIAL_IDENTITY.json').write_text(json.dumps({'base_T1_robot_sha256':expected,'files':{p:hashlib.sha256((r/p).read_bytes()).hexdigest() for p in ['source/module/tracker/model/robot.cpp','source/module/tracker/association_transaction.hpp','tests/association_transaction_test.cpp','PREREGISTERED_CONTRACT.md']}},indent=2)+'\n')
