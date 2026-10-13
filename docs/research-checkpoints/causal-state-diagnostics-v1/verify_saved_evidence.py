"""Read-only evidence check; never launches a model, detector, compiler or renderer."""
from pathlib import Path
import hashlib, json
R = Path(__file__).resolve().parent
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
def need(ok, reason):
    if not ok: raise RuntimeError(reason)
source = (R/'source/module/tracker/model/robot.cpp').read_text().splitlines(True)
kept=[]; depth=0; blocks=0
for line in source:
    if not depth and line.strip() == '#ifdef RMCS_CAUSAL_STATE_TRACE':
        depth=1; blocks+=1
    elif depth:
        if line.lstrip().startswith(('#if ', '#ifdef ', '#ifndef ')): depth+=1
        elif line.strip()=='#endif': depth-=1
    else: kept.append(line)
need(depth==0 and blocks==14, 'Unexpected diagnostic preprocessor blocks')
stripped=hashlib.sha256(''.join(kept).encode()).hexdigest()
need(stripped=='4e7ac62e766f2f6b045f7cc94be8bc4c590ca1475d64519d2533a462dc1ef75e', 'Default-off original source changed')
a=(R/'replay_off/responses.jsonl').read_bytes();b=(R/'replay_on/responses.jsonl').read_bytes()
need(a==b,'Native response byte mismatch')
rows=[json.loads(x)for x in a.splitlines()]
fields=json.loads((R/'PREREPLAY_SEAL.json').read_text())['native_fields']
need(len(rows)==501 and len(fields)==21,'Wrong prefix/contract')
need(all(set(r)==set(fields) and not r['detector_executed'] and r['inference_calls']==0 for r in rows),'Invalid output or detector inference')
for v in ('off','on'):
    need((R/f'lifecycle_{v}/stdout.log').read_text()=='PASS existing Robot lifecycle checks=90\n','Lifecycle failed')
freeze=R/'SOURCE_FREEZE.json'
checked=0
if freeze.is_file():
    for item in json.loads(freeze.read_text())['files']:
        need(sha(R/item['path'])==item['sha256'],'Frozen file drift: '+item['path']);checked+=1
print(json.dumps({'status':'PASS_SAVED_EVIDENCE_ONLY','removed_macro_blocks':blocks,'baseline_source_sha256':stripped,'requests':len(rows),'fields':len(fields),'byte_identical':True,'zero_detector_inference':True,'lifecycle_checks_each_variant':90,'frozen_files_verified':checked},indent=2))
