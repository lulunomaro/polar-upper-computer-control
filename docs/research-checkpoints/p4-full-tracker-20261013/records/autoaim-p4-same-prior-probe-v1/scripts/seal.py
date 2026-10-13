if not __debug__:raise SystemExit('Refuses optimized Python')
from pathlib import Path
import hashlib,json,datetime
R=Path(__file__).resolve().parents[1];W=R.parent

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
old=W/'autoaim-p4-tracker-rc-v1/PRE_RUN_SEAL.json';files=dict(json.loads(old.read_text())['files'])
files[str(old.relative_to(W))]=sha(old)
for folder in [R,W/'autoaim-p4-same-prior-probe-plan-v1']:
 for p in folder.rglob('*'):
  if p.is_file()and '__pycache__'not in p.parts and p.name not in ['PRE_RUN_SEAL.json']:
   files[str(p.relative_to(W))]=sha(p)
for p in [W/'autoaim-p4-tracker-rc-v1/runs/dynamic_stage1_06_combined_3.5m_s131071__combined/RC'/x for x in ['responses.jsonl','events.jsonl.gz','RESULT.json']]:files[str(p.relative_to(W))]=sha(p)
for p,h in files.items():
 if sha(W/p)!=h:raise RuntimeError('Inherited byte drift '+p)
r={'created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'scope':'Fixed two-arm local diagnosis, identity first; original frozen algorithm objects unchanged','requests_per_arm':1388,'arms':['identity','single_original'],'total_requests':2776,'max_actor_wall_s':90,'root_approved_plan_sha256':'9b22cf828496e32f80b5229795cf45e390c3c8385ac8dd05a8175f1fdf359a06','files':files}
with(R/'PRE_RUN_SEAL.json').open('x')as f:json.dump(r,f,indent=2);f.write('\n')
print(len(files),sha(R/'PRE_RUN_SEAL.json'))
