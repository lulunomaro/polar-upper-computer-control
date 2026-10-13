"""Descriptive accounting only. Does not alter any pre-registered promotion gate."""
if not __debug__:raise SystemExit('Refuses -O/-OO')
from pathlib import Path
import json,gzip,collections,statistics,math
R=Path(__file__).resolve().parents[1]
def stat(xs):
 if not xs:return {'n':0}
 x=sorted(xs);return {'n':len(x),'sum':sum(x),'mean':statistics.mean(x),'p50':statistics.median(x),'p95':x[math.ceil(.95*len(x))-1],'max':x[-1]}
def main():
 out=R/'COST_AND_SELECTION.json'
 if out.exists():raise SystemExit('Output exists')
 result=[]
 for s in json.loads((R/'EVALUATION_INPUTS.json').read_text())['streams']:
  for mode in ['RI','RC']:
   path=R/'runs'/s['name']/mode;proc=json.loads((path/'RESULT.json').read_text());pre=[];front=[];tx=[];use=[]
   with gzip.open(path/'events.jsonl.gz','rt')as f:
    for line in f:
     if not line.startswith('{'):continue
     e=json.loads(line)
     if e['event']=='p4_preflight':pre.append(e)
     if e['event']=='p4_frontend':front.append(e)
     if e['event']=='p4_init_transaction':tx.append(e)
     if e['event']=='p4_init_usage':use.append(e)
   assert len(pre)==len(front)==len(tx)==900
   assert [x['control_ns']for x in pre]==[x['control_ns']for x in front]==[x['control_ns']for x in tx]
   bounds=[p['original_calls']+p['proposed_calls']<=2*len(f['original2d'])for p,f in zip(pre,front)]
   assert all(bounds)
   result.append({'stream':s['name'],'mode':mode,'controls':2501,'positive_exposures':900,'scheduled_with_t0':901,'run_elapsed_s':proc['elapsed_s'],'extra_init_PnP_calls':stat([p['original_calls']+p['proposed_calls']for p in pre]),'per_exposure_2N_bound':all(bounds),'extra_init_host_us':stat([p['original_us']+p['proposed_us']for p in pre]),'current_original_pose_us':stat([f['original_us']for f in front]),'pixel_refine_us':stat([f['pixel_us']for f in front]),'proposed_pose_us':stat([f['proposed_us']for f in front]),'frame_selected':dict(collections.Counter(t['frame_selected']for t in tx)),'cache_selected':dict(collections.Counter(t['cache_selected']for t in tx)),'table_reasons':dict(collections.Counter(t['reason']for t in tx)),'newly_accepted_init_rows':sum(t['newly_accepted']for t in tx),'actual_init_cache_hits':sum(sum(x['hits'])for x in use),'late_faults':sum(x['fatal']for x in use)})
 with out.open('x')as f:json.dump({'scope':'Recorded offline host timings with extensive diagnostics, no NN. Not realtime or hardware latency qualification. Supplemental accounting only; no promotion gate changes.','streams':result},f,indent=2);f.write('\n')
if __name__=='__main__':main()
