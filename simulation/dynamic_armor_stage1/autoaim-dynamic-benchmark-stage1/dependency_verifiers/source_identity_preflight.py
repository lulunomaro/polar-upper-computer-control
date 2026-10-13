"""Fail-closed role binding for portable old/new regression entry points."""
from pathlib import Path
import hashlib,json
EXPECTED = {'baseline': {'commit': '40f7af130d076bcabab98613bd66745f81c7f643', 'variant': 'user_07pitch_rebuilt', 'protocol': 'portable-rmcs-distance-dr-timing-v4', 'expected_source_manifest_sha256': '06f1b7bc95250a475c41698ee5bb1d8628ba77e29154460f142f92422765bee2'}, 'latest': {'commit': '079a7fe29966fe467630f0c4ab8c3ed075edaad9', 'variant': 'candidate_latest_079a7fe', 'protocol': 'portable-rmcs-distance-dr-timing-v4-code-diagnostic-v1', 'expected_source_manifest_sha256': '8e5dc97cd2a039f623db537a7fd182b2e8c33fddaec8bbba5c637d14ac90369b'}}
def check_source_role(root,role,require_spec=True):
 root=Path(root).resolve();expected=EXPECTED[role];p=root/'headless_rebuild/CANDIDATE_EXPECTED_SHA256.json'
 if hashlib.sha256(p.read_bytes()).hexdigest()!=expected['expected_source_manifest_sha256']:raise ValueError('Wrong frozen source manifest for role '+role)
 d=json.loads(p.read_text())
 if d['commit']!=expected['commit']:raise ValueError('Wrong source commit for role '+role)
 source=root/'headless_rebuild/candidate';actual={str(x.relative_to(source)) for x in source.rglob('*') if x.is_file() and '__pycache__' not in x.parts}
 if actual!=set(d['files']):raise ValueError('Missing or unexpected production source file')
 for rel,digest in d['files'].items():
  if hashlib.sha256((source/rel).read_bytes()).hexdigest()!=digest:raise ValueError('Production source modified: '+rel)
 if require_spec:
  s=json.loads((root/'headless_rebuild/configs/candidate_spec.json').read_text())
  if s['id']!=expected['variant'] or s['protocol_id']!=expected['protocol']:raise ValueError('Spec identity does not match role '+role)
 return expected

def check_distinct_source_pair(baseline,latest):
 if Path(baseline).resolve()==Path(latest).resolve():raise ValueError('Baseline and latest must be distinct source roots')
 return {'baseline':check_source_role(baseline,'baseline'),'latest':check_source_role(latest,'latest')}
