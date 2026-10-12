from pathlib import Path
import json,hashlib
r=Path(__file__).resolve().parent;w=r.parent;files=set()
for f in ['PREREGISTERED_CONTRACT.md','AMENDMENT_01_NUMERIC_VALIDITY.md','INPUT_STREAMS.json','source/module/tracker/model/robot.cpp','source/module/tracker/association_transaction.hpp','BUILD_MANIFEST.json','replay_numeric.py','build_fixtures.py','candidate','isolation','tests/association_transaction_test.cpp','UNIT_TESTS.log','implement_candidate.py','INITIAL_IDENTITY.json']:files.add(r/f)
for row in json.loads((r/'BUILD_MANIFEST.json').read_text()):
 for arg in row['compile']+row['link']:
  p=Path(arg)
  if p.is_absolute() and p.is_file():files.add(p)
for s in json.loads((r/'INPUT_STREAMS.json').read_text()):files.add(Path(s['run'])/'actor.jsonl.gz');files.add(w/'association-shadow-audit/runs'/s['name']/'trace.jsonl')
files.add(w/'association-shadow-audit/shadow_combined')
for p in (w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/configs').glob('*'):
 if p.is_file():files.add(p)
for name in ['motion','recorded','lifecycle']:files.add(w/f'association-shadow-audit/{name}_main.o')
for i in range(2,6):files.add(w/f'tracking-prediction-review/guarded-clean-verification/model_{i}.o')
for p in [w/'independent-aim-review/motion_noise_review.cpp',w/'independent-aim-review/motion_guarded.csv',w/'association-shadow-audit/independent_review/FINAL_REVIEW_SIGNOFF.json',w/'association-shadow-audit/independent_review/DYNAMIC_REVIEW.json',w/'tracking-prediction-review/guarded_source/test/tracker_posterior_readiness_test.cpp',w/'tracking-prediction-review/guarded_source/test/tracker_projection/fixtures/initial_association.json',w/'association-shadow-audit/lifecycle_shadow.cpp']:files.add(p)
for relative in ['source/module/tracker/model/robot.cpp','source/module/tracker/association_transaction.hpp','PREREGISTERED_CONTRACT.md','independent_review/FINAL_REVIEW_SIGNOFF.json','DYNAMIC_COMPARISON.json','FIXTURE_COMPARISON.json','LEGAL_REVERSAL_TRANSIENT.json','KNOWN_ONSET_PREVIOUS_POSTERIOR.json']:files.add(w/'association-transaction-candidate'/relative)
out={'purpose':'Freeze first T2 behavior evaluation following T1 negative evidence; no T2 algorithm behavior evaluation has occurred before this seal. Includes signed prior observation traces, original actors, binaries, source/helpers, commands, link objects, configs and existing fixture inputs. It is not a whole OS/hardware or transitive system-library freeze.','files':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}}
with (r/'PREREPLAY_SEAL.json').open('x') as f:json.dump(out,f,indent=2);f.write('\n')
print('sealed',len(files),'files',hashlib.sha256((r/'PREREPLAY_SEAL.json').read_bytes()).hexdigest())
