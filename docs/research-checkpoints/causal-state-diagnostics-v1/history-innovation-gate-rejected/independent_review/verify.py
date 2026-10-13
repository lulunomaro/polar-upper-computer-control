from pathlib import Path
import json,math,hashlib,collections
R=Path('autoaim-t3b-history-gate-design-v1');O=Path('autoaim-t3b-history-gate-independent-review-v1');sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();read=lambda p:[json.loads(l)for l in Path(p).read_text().splitlines()if l.startswith('{')]
report=json.loads((R/'DISTRIBUTION.json').read_text());decisions=json.loads((R/'DECISIONS.json').read_text())
for p,h in report['files'].items():assert sha(R/('PREREGISTRATION.md'if p=='contract'else 'count_triggers.py'))==h if p in ('contract','script')else sha(p)==h
paths={'actual_T3B_case03':Path('autoaim-causal-t3b-diagnostic-replay-v1/capture/events.jsonl')}
for case in ('03_sine_reversing','05_whole_target_vertical_sine','06_combined'):paths['T2_fixed_input_'+case]=Path('fire-horizon-consistency-candidate/trace')/('dynamic_stage1_'+case+'_3.5m_s131071')/'events.jsonl'
summary=[]
for name,path in paths.items():
 actual=name.startswith('actual');hist=collections.defaultdict(list);ds={x['control_ns']:x for x in decisions['cohorts'][name]};total=0;allows=0;changed=0
 for e in read(path):
  if actual and e['event']=='model_initialization':hist[e['genre']]=[]
  if actual and e['event']=='model_correction_commit':
   h=(e['commits'],e['accepted'],e['correction_consistent'],e['update_count'],(e['instance_epoch'],e['basis_epoch'])if e['identity_valid']else None,e['omega_after'],abs(math.remainder(e['theta_after']-e['theta_before'],2*math.pi)),abs(e['omega_after']-e['omega_before']));hist[e['genre']]=(hist[e['genre']]+[h])[-2:]
  elif not actual and e['event']=='transaction_decision':
   t=e['trials'][e['chosen']];p=e['prior_state'];s=t['state'];h=(t['count'],t['regular'],t['ready'],t['count'],None,s[7],abs(math.remainder(s[6]-p[6],2*math.pi)),abs(s[7]-p[7]));hist[e['genre']]=(hist[e['genre']]+[h])[-2:]
  if e['event']!='fire_horizon':continue
  d=ds[e['control_ns']];hs=hist[e['genre']];eligible=e['boundary'] and len(e['input_points'])==4;aligned=bool(hs) and hs[-1][5]==e['omega'];H=e['increment']+(e['iterations'][-1]['time_out']if e['iterations']else e['final_fly_time']);W=abs(e['pre_aim_offset']);base=eligible and aligned and len(hs)==2
  if base:base=all(x[1]and x[2]and x[3]>=10 for x in hs)and hs[1][0]==hs[0][0]+1 and all(math.isfinite(x) for x in [H,W,hs[0][6],hs[0][7],hs[1][6],hs[1][7]])and H>0 and W>0
  U=max(x[6]for x in hs)+H*max(x[7]for x in hs)if base else None
  proxy=bool(base and U<W);strict=bool(proxy and actual and hs[0][4]is not None and hs[0][4]==hs[1][4]);assert proxy==d['observable_proxy_allow'] and strict==d['strict_allow'],(name,e['control_ns'])
  if d['metric'] is not None:assert d['metric']['H_s']==H and d['metric']['window_rad']==W
  total+=1;allows+=int(strict and d['incoming_success']);changed+=int(proxy and d['incoming_success']and d['paired_original_candidate_response_differs'])
 summary.append({'name':name,'controls_verified':total,'strict_successful_allows':allows,'proxy_keeps_changed_output':changed})
expected=report['cohorts']
for a,b in zip(summary,expected):assert a['controls_verified']==b['fire_controls'];assert a['strict_successful_allows']==b['strict_keep_t3b'];assert a['proxy_keeps_changed_output']==b['proxy_keeps_response_different_from_t2']
shots=decisions['actual_case03_original_shots'];assert len(shots)==56;inc=[x for x in shots if x['original_branch']=='incoming'];assert len(inc)==19 and sum(x['strict_allow']for x in inc)==16
out={'status':'PASS_NEGATIVE_RESEARCH_RECORD_NO_ACTIVATION','cohorts':summary,'all_original_shots':56,'incoming_shots':19,'strict_kept_incoming':16,'no_threshold_sweep':True,'controller_executed':False,'statistical_bound_proven':False,'constant_validation_available':False,'vertical_strict_generation_available':False}
(O/'AUDIT.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
