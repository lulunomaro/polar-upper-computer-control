"""Freeze complete prepared source and CPU qualification before native execution."""
from pathlib import Path
import argparse,datetime,json,os,sys
if sys.flags.optimize:raise RuntimeError('Run without -O')
sys.path.insert(0,str(Path(__file__).resolve().parent))
from python_runtime_identity import capture,require_current
require_current()
from freeze_integrity import HERE,H,PLAN_SHA,project_files,external_files,check_cpu_evidence,verify_snapshot
p=argparse.ArgumentParser();p.add_argument('--baseline',type=Path,required=True);p.add_argument('--combined',type=Path,required=True);a=p.parse_args()
out=HERE/'SOURCE_SNAPSHOT.json'
if out.exists():raise RuntimeError('Do not overwrite a pre-native source snapshot')
check_cpu_evidence();roots={'baseline':os.path.relpath(a.baseline.resolve(),HERE),'combined':os.path.relpath(a.combined.resolve(),HERE)};external,locks=external_files(roots);j={'schema':'dynamic-source-snapshot-v1','created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'status':'CPU qualified; native qualification not executed','plan_sha256':PLAN_SHA,'source_roots':roots,'source_root_lock_sha256':locks,'files':project_files(),'external_runtime_files':external,'python_runtime_identity':capture(),'scope':'Explicit project paths and inherited source/runtime files; not a guarantee over all host operating-system files or unqualified image-domain realism.'};out.write_text(json.dumps(j,indent=2)+'\n');verify_snapshot(H(out));print(H(out))
