if not __debug__:raise SystemExit('Refuses -O/-OO before output')
from pathlib import Path
import json,gzip,math,statistics,hashlib,struct,collections,sys
R=Path(__file__).resolve().parent;W=R.parent;C=W/'autoaim-p4-tracker-rc-v1';A=W/'autoaim-p4-tracker-integration-v1'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def rows(p):
 with(gzip.open(p,'rt')if str(p).endswith('.gz')else open(p))as f:
  for l in f:
   if l.startswith('{'):yield json.loads(l)
def exact(x,y):
 if type(x)is not type(y):return False
 if isinstance(x,float):return struct.pack('!d',x)==struct.pack('!d',y)
 if isinstance(x,list):return len(x)==len(y)and all(exact(a,b)for a,b in zip(x,y))
 if isinstance(x,dict):return x.keys()==y.keys()and all(exact(x[k],y[k])for k in x)
 return x==y
def stat(xs):
 xs=[x for x in xs if x is not None]
 if not xs:return {'n':0}
 ys=sorted(xs);return {'n':len(xs),'mean':statistics.mean(xs),'rms':math.sqrt(statistics.mean(x*x for x in xs)),'min':ys[0],'p50':statistics.median(xs),'p95':ys[math.ceil(.95*len(xs))-1],'max':ys[-1]}
def dump(p,x):
 b=(json.dumps(x,indent=2,allow_nan=False)+'\n').encode()
 if str(p).endswith('.gz'):
  with p.open('xb')as f,gzip.GzipFile(filename='',mode='wb',fileobj=f,mtime=0,compresslevel=1)as z:z.write(b)
 else:
  with p.open('xb')as f:f.write(b)
def events(path):
 kinds={'p4_frontend','p4_preflight','p4_init_transaction','p4_init_usage','transaction_decision','model_correction_commit','p4_init_full_state'};out={k:{}for k in kinds}
 for e in rows(path):
  k=e['event']
  if k in kinds:out[k].setdefault(e['control_ns'],[]).append(e)
 return out
def one(ev,k,ns,required=False,genre=None):
 x=[e for e in ev[k].get(ns,[])if genre is None or e.get("genre")==genre]
 if len(x)>1:raise ValueError('Nonunique '+k)
 if required and not x:raise ValueError('Missing '+k)
 return x[0]if x else None
def pixel(a,b):
 if len(a)!=len(b):raise ValueError('Object sizes changed')
 dis=[];height=[]
 for u,v in zip(a,b):
  if not exact({k:u[k]for k in ['id','color','shape','confidence']},{k:v[k]for k in ['id','color','shape','confidence']}):raise ValueError('Metadata changed')
  dis.append(math.sqrt(sum((x-y)**2 for aa,bb in zip(u['corners'],v['corners'])for x,y in zip(aa,bb))/4))
  h=lambda q:(math.dist(q['corners'][0],q['corners'][3])+math.dist(q['corners'][1],q['corners'][2]))/2
  height.append(None if h(u)==0 else h(v)/h(u)-1)
 return {'point_displacement_rms_px':dis,'relative_height_change':height,'mean_point_displacement_px':statistics.mean(dis)if dis else None,'mean_relative_height_change':statistics.mean(x for x in height if x is not None)if any(x is not None for x in height)else None}
def summarize(rr):
 fields=['rc_abs_error','r0_abs_error','squared_error_delta','prior_squared_error_delta','update_squared_error_delta','rc_delta_omega','r0_delta_omega','actual_pixel_displacement_px','actual_relative_height_change','intervention_magnitude_change_px','truth_omega']
 return {'exposures':len(rr),'correction_coverage':dict(collections.Counter(x['correction_coverage']for x in rr)),'fields':{k:stat([x[k]for x in rr])for k in fields},'rc_consistency':dict(collections.Counter(str(x['rc_consistent'])for x in rr)),'r0_consistency':dict(collections.Counter(str(x['r0_consistent'])for x in rr))}
def initializations_by_genre(control):
 out=collections.defaultdict(set)
 for x in control['all_initializations']+control['all_committed_resets']:out[x['genre']].add(x['control_ns'])
 return dict(out)
def main():
 seal=json.loads((R/'PRE_RUN_SEAL_REV03.json').read_text())
 for p,h in seal['files'].items():
  if sha(W/p)!=h:raise ValueError('Identity drift '+p)
 if (R/'RESULT.json').exists()or(R/'outputs').exists():raise SystemExit('Output exists')
 (R/'outputs').mkdir();summary=[];pooled=[];mismatches=[];allhits=[]
 streams=json.loads((C/'EVALUATION_INPUTS.json').read_text())['streams']
 for s in streams:
  name=s['name'];ce=events(C/'runs'/name/'RC/events.jsonl.gz');be=events(A/'runs'/name/'R0/events.jsonl.gz');gate=json.loads((C/'results'/name/'FULL_GATE.json').read_text());control=gate['controls'];any_init={v:{x['control_ns']for x in control[v]['all_initializations']+control[v]['all_committed_resets']}for v in ['t2','candidate']};init={v:{x['control_ns']for x in control[v]['all_initializations']+control[v]['all_committed_resets']if x['genre']==4}for v in ['t2','candidate']};init_by_genre={v:initializations_by_genre(control[v])for v in ['t2','candidate']};om={v:{x['exposure_ns']:x for x in json.load(gzip.open(C/'results'/name/(v+'_OMEGA_ROWS.json.gz'),'rt'))}for v in ['t2','candidate']}
  rr=[];parity=collections.Counter();hitrows=[];previous=None;previous_mag=None
  for ns in sorted(ce['p4_frontend']):
   f=one(ce,'p4_frontend',ns,True);bf=one(be,'p4_frontend',ns,True);p=one(ce,'p4_preflight',ns,True);tx=one(ce,'p4_init_transaction',ns,True);u=one(ce,'p4_init_usage',ns,True);ex=f['exposure_ns']
   if not exact(f['original2d'],bf['original2d'])or not exact(f['original3d'],bf['original3d']):raise ValueError('Current original frontend mismatch')
   pix=pixel(f['original2d'],f['proposed2d']);sel=tx['frame_selected'];trans=('first'if previous is None else previous+'->'+sel);mag=pix['mean_point_displacement_px']if sel=='proposed'else 0.;rel=pix['mean_relative_height_change']if sel=='proposed'else 0.
   for variant in ['original','proposed']:
    cache=p[variant+'_cache'];poses={x['input_id']:x for x in f[variant+'3d']}
    if len(poses)!=len(f[variant+'3d']):raise ValueError('Duplicate pose index')
    for entry in cache['entries']:
     i=entry['source_index'];parity['entries']+=1;parity['genre_'+str(entry['key']['genre'])]+=1;parity['fixed_normal_pitch_'+str(entry['fixed_normal_pitch'])]+=1
     if entry['success']!=(i in poses):mismatches.append({'stream':name,'ns':ns,'variant':variant,'index':i,'kind':'success'})
     elif entry['success']:
      raw=entry['result'][0];pose=poses[i];parity['successful_pairs']+=1
      if not exact({k:raw[k]for k in ['id','color','p','q']},{k:pose[k]for k in ['id','color','p','q']}):mismatches.append({'stream':name,'ns':ns,'variant':variant,'index':i,'kind':'geometry','raw':raw,'pose':pose})
   cache=p[sel+'_cache']
   if len(u['hits'])!=len(cache['entries']):raise ValueError('Init hit identity mismatch')
   for entry,h in zip(cache['entries'],u['hits']):
    if not h:continue
    rank=entry['rank'][0]if len(entry['rank'])==1 else None
    if rank is None:raise ValueError('Missing init rank')
    row={'stream':name,'control_ns':ns,'exposure_ns':ex,'selection':sel,'source_index':entry['source_index'],'entry_genre':entry['key']['genre'],'hits':h,'enabled':entry['enabled'],'success':entry['success'],'legacy_branch':rank['legacy'],'chosen_branch':rank['chosen'],'rank_changed_branch':rank['chosen']!=rank['legacy'],'authoritative_init_same_frame_same_genre':ns in init_by_genre['candidate'].get(entry['key']['genre'],set()),'same_frame_any_genre_speculative_init_logs':sum(x['speculative']for x in ce['p4_init_full_state'].get(ns,[])),'same_frame_any_genre_non_speculative_init_logs':sum(not x['speculative']for x in ce['p4_init_full_state'].get(ns,[]))};hitrows.append(row)
   cm,bm=om['candidate'].get(ex),om['t2'].get(ex);ct,bt=one(ce,'transaction_decision',ns,genre=4),one(be,'transaction_decision',ns,genre=4);cc,bc=one(ce,'model_correction_commit',ns,genre=4),one(be,'model_correction_commit',ns,genre=4)
   if cm and bm and cm['truth']!=bm['truth']:raise ValueError('Truth time mismatch')
   truth=cm['truth']if cm else bm['truth']if bm else None;coverage='both'if cm and bm else'RC_only'if cm else'R0_only'if bm else'neither';sq=cm['signed_error']**2-bm['signed_error']**2 if cm and bm else None;pr=None
   if ct and bt and truth is not None:pr=(ct['prior_state'][7]-truth)**2-(bt['prior_state'][7]-truth)**2
   co=lambda t:None if not t else t['trials'][t['chosen']]['state'][7]-t['prior_state'][7]
   a=lambda t:None if not t else {'anchor':t['trials'][t['chosen']]['anchor'],'accepted_mask':t['trials'][t['chosen']]['accepted_mask'],'bars':[x['id']for x in t['trials'][t['chosen']]['bars']]}
   row={'stream':name,'control_ns':ns,'exposure_ns':ex,'transition':trans,'selection':sel,'rc_authoritative_init':ns in init['candidate'],'r0_authoritative_init':ns in init['t2'],'rc_any_genre_init':ns in any_init['candidate'],'r0_any_genre_init':ns in any_init['t2'],'frontend_reason':f['reason'],'init_table_reason':tx['reason'],'changed_mask':f['changed'],'pixel':pix,'actual_pixel_displacement_px':mag,'actual_relative_height_change':rel,'intervention_magnitude_change_px':None if previous_mag is None or mag is None else mag-previous_mag,'correction_coverage':coverage,'truth_omega':truth,'rc_abs_error':None if not cm else cm['absolute_error'],'r0_abs_error':None if not bm else bm['absolute_error'],'squared_error_delta':sq,'prior_squared_error_delta':pr,'update_squared_error_delta':None if sq is None or pr is None else sq-pr,'rc_delta_omega':co(ct),'r0_delta_omega':co(bt),'rc_prior_omega_variance':None if not ct else ct['prior_covariance'][84],'r0_prior_omega_variance':None if not bt else bt['prior_covariance'][84],'rc_consistent':None if not cc else cc['correction_consistent'],'r0_consistent':None if not bc else bc['correction_consistent'],'rc_association':a(ct),'r0_association':a(bt)};rr.append(row);previous=sel;previous_mag=mag
  if len(rr)!=900:raise ValueError('Missing exposure rows')
  by={}
  for key in sorted({(x['transition'],x['rc_authoritative_init'])for x in rr}):by[str(key)]=summarize([x for x in rr if(x['transition'],x['rc_authoritative_init'])==key])
  intervals=[]
  if len(gate['omega']['t2']['recovery'])!=len(gate['omega']['candidate']['recovery']):raise ValueError('Missing recovery interval')
  for b,c in zip(gate['omega']['t2']['recovery'],gate['omega']['candidate']['recovery']):
   if b['reversal_ns']!=c['reversal_ns']or b['interval_end_ns']!=c['interval_end_ns']:raise ValueError('Recovery identity')
   if b['delay_s']is not None and(c['delay_s']is None or c['delay_s']>b['delay_s']+1e-9):
    inside=[x for x in rr if b['reversal_ns']<x['exposure_ns']<b['interval_end_ns']];intervals.append({'baseline':b,'candidate':c,'whole_interval':summarize(inside),'exposure_rows':[x['exposure_ns']for x in inside],'transitions':dict(collections.Counter(x['transition']for x in inside)),'initializations':[x['exposure_ns']for x in inside if x['rc_authoritative_init']]})
  d={'stream':name,'omega_genre':4,'other_model_event_counts':{v:{k:sum(e.get('genre')!=4 for es in ev[k].values()for e in es)for k in ['transaction_decision','model_correction_commit']}for v,ev in [('t2',be),('candidate',ce)]},'parity':dict(parity),'all':summarize(rr),'by_transition_and_rc_init':by,'init_cache_use':hitrows,'worse_recovery_intervals':intervals,'full4_loss_control_ns':sorted(set(control['t2']['opportunity_ns']['full4_cache'])-set(control['candidate']['opportunity_ns']['full4_cache'])),'tracking_loss_control_ns':sorted(set(control['t2']['opportunity_ns']['tracking'])-set(control['candidate']['opportunity_ns']['tracking']))};summary.append(d);pooled+=rr;allhits+=hitrows;dump(R/'outputs'/(name+'_ROWS.json.gz'),rr);dump(R/'outputs'/(name+'_SUMMARY.json'),d);print(name,dict(parity),flush=True)
 by={k:summarize([x for x in pooled if x['transition']==k])for k in sorted({x['transition']for x in pooled})}
 for p,h in seal['files'].items():
  if sha(W/p)!=h:raise ValueError('Input drift '+p)
 dump(R/'RESULT.json',{'scope':'Read-only descriptive strata, no new actor/GT inputs/causal remedy claim.','streams':summary,'total_exposures':len(pooled),'default_init_pose_parity_mismatches':mismatches,'pooled_by_transition':by,'actual_init_hit_records':len(allhits),'actual_init_calls':sum(x['hits']for x in allhits),'selected_nonlegacy_rank_init_records':[x for x in allhits if x['rank_changed_branch']]})
if __name__=='__main__':main()
