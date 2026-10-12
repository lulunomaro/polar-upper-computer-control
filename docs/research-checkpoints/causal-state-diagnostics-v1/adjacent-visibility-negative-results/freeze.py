from pathlib import Path
import json,hashlib,gzip,shutil
R=Path(__file__).resolve().parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
old=json.loads((R/'IMPLEMENTATION_SEAL.json').read_text())['files'];key='autoaim-adjacent-visibility-recovery-v1/micro_main.cpp';assert sha(R/'micro_main_initial.cpp')==old[key]
(R/'SEAL_HISTORY.json').open('x').write(json.dumps({'old_seal_unchanged':sha(R/'IMPLEMENTATION_SEAL.json'),'superseded_path_mapping':{key:{'original_sha256':old[key],'preserved_original':'micro_main_initial.cpp','current_revision':'micro_main.cpp','current_sha256':sha(R/'micro_main.cpp'),'revision_record':'MICRO_FIXTURE_REV02.json'}},'baseline_first_failure':'prerequisites/micro_baseline/events.jsonl','source_rules_and_three_actor_objects_unchanged_after_build':True},indent=2)+'\n')
equivs=[]
for p in R.rglob('*.jsonl'):
 if p.stat().st_size<100000:continue
 dst=p.with_suffix(p.suffix+'.gz')
 with p.open('rb')as f,dst.open('xb')as of,gzip.GzipFile(fileobj=of,mode='wb',mtime=0)as g:shutil.copyfileobj(f,g)
 with gzip.open(dst,'rb')as g:assert hashlib.sha256(g.read()).hexdigest()==sha(p)
 equivs.append({'raw':str(p.relative_to(R)),'raw_sha256':sha(p),'gzip':str(dst.relative_to(R)),'gzip_sha256':sha(dst)})
(R/'RAW_GZIP_EQUIVALENCE.json').open('x').write(json.dumps(equivs,indent=2)+'\n')
allow=[]
for p in R.rglob('*'):
 if not p.is_file()or '__pycache__'in p.parts or 'bin'in p.relative_to(R).parts or p.suffix=='.o':continue
 if p.suffix=='.jsonl'and p.with_suffix(p.suffix+'.gz').exists():continue
 if p.name=='SOURCE_FREEZE.json':continue
 allow.append(str(p.relative_to(R)))
files={n:sha(R/n)for n in sorted(allow)}
(R/'SOURCE_FREEZE.json').open('x').write(json.dumps({'status':'REJECTED_FIXED_RULE_MECHANISM_E_NO_PERFORMANCE_RUNS','files':files,'excluded_rebuildable_objects_and_binaries':'BUILD_MANIFEST records all identities; no deployment','gzip_equivalence_manifest':'RAW_GZIP_EQUIVALENCE.json','independent_review':'pending final output audit'},indent=2)+'\n')
print('FILES',len(files),'FREEZE',sha(R/'SOURCE_FREEZE.json'))
