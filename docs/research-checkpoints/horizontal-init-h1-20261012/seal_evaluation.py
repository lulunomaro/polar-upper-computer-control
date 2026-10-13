from pathlib import Path
import json,hashlib
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=json.loads((R/'BUILD_MANIFEST_REV02.json').read_text());files={**m['files'],**m['binaries']}
for p,h in files.items():
 if sha(p)!=h:raise RuntimeError('Before-replay drift '+p)
for p in R.rglob('*'):
 if p.is_file()and p.suffix in('.py','.hpp','.cpp','.md','.patch')and '__pycache__'not in str(p):files[str(p)]=sha(p)
for p in [R/'BUILD_MANIFEST_REV02.json',R/'FOCUS_RESULT.json',R/'PROPOSAL_SEAL.json',W/'autoaim-cross-basis-geometry-evaluation-v1/FINAL_CHECKPOINT_FILES.json',W/'autoaim-angular-continuous-q-candidate-v1/INPUTS.json']:
 files[str(p)]=sha(p)
inputs=json.loads((W/'autoaim-angular-continuous-q-candidate-v1/INPUTS.json').read_text())
for p,h in inputs['files'].items():
 if sha(p)!=h:raise RuntimeError('Original input drift '+p)
 # PNG identities verified now; numeric replay does not read or re-run inference.
 files[p]=h
for s in inputs['streams']:
 b=W/'autoaim-adjacent-visibility-recovery-v1/runs'/s['name']/'baseline'if s['name']=='development03'else W/'autoaim-observation-conditioned-numeric-v1/runs'/s['name']/'baseline'
 for p in [b/'events.jsonl',b/'responses.jsonl',Path(s['case']),Path(s['source_run'])/'launches.json.gz']:files[str(p)]=sha(p)
for p in (W/'autoaim-t2-stage1-regression/runtime/dynamic_revision').glob('*.py'):files[str(p)]=sha(p)
head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
for p in [head/'configs/candidate.yaml',head/'configs/candidate_executor.yaml',head/'configs/candidate_spec.json']:files[str(p)]=sha(p)
(R/'EVALUATION_PRE_RUN_SEAL.json').open('x').write(json.dumps({'scope':'Before7 isolation/candidate replays or18 motion fixture performance; source/config/original streams and all PNG hashes verified, no new inference','files':files},indent=2)+'\n');print(len(files),'sealed')
