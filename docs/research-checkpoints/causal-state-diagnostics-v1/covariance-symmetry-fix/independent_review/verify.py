from pathlib import Path
import json,struct,hashlib,gzip,collections
R=Path('autoaim-covariance-symmetry-fix-v1');O=Path('autoaim-covariance-symmetry-independent-review-v1');read=lambda p:[json.loads(x)for x in Path(p).read_text().splitlines()if x.startswith('{')];sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert sha(R/'SOURCE_FREEZE.json')=='921a98586685225f35a1c919abbb34fb2f5ed2a91e0748b193984327ee0bd60a'
m=json.loads((R/'SOURCE_FREEZE.json').read_text())
for x in m['files']:assert sha(R/x['path'])==x['sha256'];assert (R/x['path']).stat().st_size==x['bytes']
for x in m['raw_local_evidence_with_gzip_equivalents']:assert hashlib.sha256(gzip.decompress((R/x['gzip_path']).read_bytes())).hexdigest()==x['sha256']==sha(R/x['path'])
s=json.loads((R/'PRE_REPLAY_SEAL.json').read_text())
for group in ('files','original_pngs_read_for_shape_only'):
 for p,h in s[group].items():assert sha(p)==h
orig=read('autoaim-causal-t3b-diagnostic-replay-v1/capture/responses.jsonl');base=read(R/'replay_baseline/responses.jsonl');cand=read(R/'replay_candidate/responses.jsonl');assert len(orig)==len(base)==len(cand)==2501

def leaves(x,path=''):
 if isinstance(x,dict):return {k:v for key,val in x.items() for k,v in leaves(val,path+'.'+key if path else key).items()}
 if isinstance(x,list):return {k:v for i,val in enumerate(x)for k,v in leaves(val,f'{path}[{i}]').items()}
 return {path:(type(x).__name__,struct.pack('>d',x)if isinstance(x,float)else x)}
allowed={'runner_identity','detector_executed','inference_calls'};diffs=[];counts=collections.Counter();maxabs=collections.defaultdict(float);protocol=collections.Counter()
for i,(a,b,c)in enumerate(zip(orig,base,cand)):
 assert len(a)==len(b)==len(c)==21 and a.keys()==b.keys()==c.keys();assert b['inference_calls']==c['inference_calls']==0 and not b['detector_executed']and not c['detector_executed']
 la,lb,lc=leaves(a),leaves(b),leaves(c)
 for p in set(la)|set(lb):
  if la.get(p)!=lb.get(p):assert p in allowed,(i,p);protocol[p]+=1
 ds=[p for p in set(lb)|set(lc)if lb.get(p)!=lc.get(p)]
 if ds:diffs.append(i)
 for p in ds:
  top=p.split('[')[0];assert top in ('direction','robot_center'),(i,p);counts[top]+=1;j=int(p.split('[')[1][:-1]);maxabs[top]=max(maxabs[top],abs(b[top][j]-c[top][j]))
 assert b['should_shoot']==c['should_shoot'] and b['tracking']==c['tracking']
logged=read(R/'ALL_NATIVE_DIFFERENCES.jsonl');assert [x['request_index']for x in logged]==diffs
assert len(diffs)==2254 and sum(x['should_shoot']for x in cand)==409 and sum(x['tracking']for x in cand)==2389
# Verify each recorded changed leaf really differs with exactly retained values and hex.
for row in logged:
 i=row['request_index'];paths=[]
 for d in row['leaf_differences']:
  p=d['path'];top=p.split('[')[0];j=int(p.split('[')[1][:-1]);a,b=base[i][top][j],cand[i][top][j];assert d['baseline']==a and d['candidate']==b and d['baseline_hex']==a.hex() and d['candidate_hex']==b.hex();paths.append(p)
 expected=[p for p in leaves(base[i])if leaves(base[i])[p]!=leaves(cand[i])[p]];assert set(paths)==set(expected)
# Discrete stderr leaves, never round away continuous differences.
da,db=read(R/'replay_baseline/stderr.jsonl'),read(R/'replay_candidate/stderr.jsonl');assert len(da)==len(db)==3289;discrete_diff=[]
for i,(a,b)in enumerate(zip(da,db)):
 la,lb=leaves(a),leaves(b);assert la.keys()==lb.keys()
 for p in la:
  if la[p]!=lb[p]and la[p][0]!='float':discrete_diff.append((i,p))
assert not discrete_diff,discrete_diff[:5]
res={'status':'PASS_BOUNDED_NUMERICAL_REPAIR_QUALIFICATION','frozen_files':len(m['files']),'gzip_equivalents':len(m['raw_local_evidence_with_gzip_equivalents']),'requests_each':2501,'fields_each':21,'baseline_image_protocol_differences':dict(protocol),'remaining_18_image_fields_bitwise_exact':True,'candidate_changed_responses':len(diffs),'leaf_counts':dict(counts),'max_absolute_change':dict(maxabs),'shoot_true_each':409,'tracking_true_each':2389,'discrete_diagnostic_changes':0,'all_native_differences_retained':True,'reviewer_inference_or_compile':False,'hitrate_improvement_established':False,'closed_loop_qualified':False}
(O/'OUTPUT_AUDIT.json').write_text(json.dumps(res,indent=2)+'\n');print(json.dumps(res,indent=2))
