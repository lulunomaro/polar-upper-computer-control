"""Qualify a freshly bootstrapped portable workspace on its current computer.

No downloads, Git operations, or historical overwrite. Actual qualification
runs real model/renderer twice per variant. --dry-run only prints commands.
"""
import argparse,json,pathlib,subprocess,sys
from source_identity_preflight import check_source_role
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=pathlib.Path,required=True);p.add_argument('--role',choices=['baseline','latest'],required=True);p.add_argument('--dry-run',action='store_true');a=p.parse_args();r=a.root.resolve()
assert (r/'benchmark/runner.py').is_file() and (r/'scripts/freeze_execution.py').is_file()
check_source_role(r,a.role,require_spec=False)
if (r/'registration/EXECUTION_LOCK.json').exists():raise SystemExit('Existing frozen workspace: prepare a new directory; do not overwrite qualification.')
py=r/'.venv/bin/python';variants=['candidate','upstream'] if a.role=='baseline' else ['candidate']
cmds=[[str(py),'-m','unittest','discover','-s','tests','-v'],[str(py),'-m','unittest','discover','-s','timing_revision','-p','test*.py']]
for v in variants:
 for suffix in ('02','03'):
  cmds.append([str(py),'-m','benchmark.runner','--pair','nominal_2.5m_p4pi_none_s1729','--spec',f'headless_rebuild/configs/{v}_spec.json','--out',f'runs/qualification/{v}_{suffix}','--diagnostic-smoke','--archive-inputs'])
cmds.append([str(py),'scripts/freeze_execution.py']+(['--variants','candidate'] if a.role=='latest' else []))
if a.dry_run:print(json.dumps({'dry_run':True,'root':str(r),'role':a.role,'commands':cmds},indent=2));sys.exit(0)
if not (r/'headless_rebuild/BUILD_QUALIFICATION.json').is_file():raise SystemExit('Run python3 headless_rebuild/bootstrap.py in this fresh root first.')
b=json.loads((r/'headless_rebuild/BUILD_QUALIFICATION.json').read_text());assert b['status']=='HEADLESS_BUILD_AND_PROTOCOL_QUALIFIED'
for v in variants:
 for suffix in ('02','03'):
  if (r/f'runs/qualification/{v}_{suffix}').exists():raise SystemExit('Existing qualification run retained; choose a fresh workspace instead of overwriting.')
evidence=r/'evidence';evidence.mkdir(exist_ok=True)
log=evidence/('unit-tests-final.log' if a.role=='baseline' else 'unit-tests-after-variant-registration.log')
planned_logs=[log]+[evidence/f'relocated_qualification_{i:02d}.log' for i in range(1,len(cmds)-1)]
if any(x.exists() for x in planned_logs):raise SystemExit('Existing qualification log retained; choose a new workspace.')
with log.open('x') as f:
 for c in cmds[:2]:
  cp=subprocess.run(c,cwd=r,stdout=f,stderr=subprocess.STDOUT)
  if cp.returncode:raise SystemExit('Unit tests failed; preserved '+str(log))
for i,c in enumerate(cmds[2:],1):
 f=evidence/f'relocated_qualification_{i:02d}.log'
 with f.open('x') as stream:
  cp=subprocess.run(c,cwd=r,stdout=stream,stderr=subprocess.STDOUT)
 if cp.returncode:raise SystemExit('Qualification failed; preserved '+str(f))
print(json.dumps({'status':'new_host_qualification_completed','root':str(r),'execution_lock':str(r/'registration/EXECUTION_LOCK.json'),'scope':'local determinism only; cross-hardware score equivalence not assumed'}))
