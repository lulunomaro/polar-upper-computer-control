if not __debug__:raise SystemExit('Refuses optimized Python')
from pathlib import Path
import json,hashlib,datetime
R=Path(__file__).resolve().parents[1]
files={str(p.relative_to(R)):hashlib.sha256(p.read_bytes()).hexdigest()for p in sorted(R.rglob('*'))if p.is_file()and '__pycache__'not in p.parts and p.name!='FINAL_SOURCE_OUTPUT_FREEZE.json'}
r={'status':'COMPLETE_LOCAL_DIAGNOSIS_NOT_AN_ALGORITHM_CANDIDATE','created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'files':files}
with(R/'FINAL_SOURCE_OUTPUT_FREEZE.json').open('x')as f:json.dump(r,f,indent=2);f.write('\n')
print(len(files),hashlib.sha256((R/'FINAL_SOURCE_OUTPUT_FREEZE.json').read_bytes()).hexdigest())
