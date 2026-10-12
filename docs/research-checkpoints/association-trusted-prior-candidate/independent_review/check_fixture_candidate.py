"""Evaluate saved fixed fixtures, no native execution and no policy edits."""
from pathlib import Path
import numpy as np,json,hashlib,math,collections,sys
r=Path(__file__).resolve().parents[1];w=r.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
sys.path.insert(0,str(r/'independent_review'));from check_transaction_logs import audit_trace

def csvrows(p):return np.array([[float(x) for x in s.split(',')] for s in p.read_text().splitlines() if s and s[0].isdigit() and ',' in s])
manifest=json.loads((r/'FIXTURE_MANIFEST.json').read_text()); completed=[x for x in manifest if 'case' in x]
assert len(completed)==6 and all(x['exit_code']==0 for x in completed),completed
for x in completed:assert x['binary_sha256']==sha(r/(x['case']+'_'+x['variant']))
a=csvrows(w/'independent-aim-review/motion_guarded.csv');b=csvrows(r/'motion_isolation_trace.jsonl');c=csvrows(r/'motion_candidate_trace.jsonl')
assert a.shape==b.shape==c.shape==(6498,15);assert np.array_equal(a,b);assert np.array_equal(a[:,:3],c[:,:3]);assert np.isfinite(c).all()
rows=[]
for scenario in range(6):
    for speed in [0,4*math.pi,-4*math.pi]:
        mask=(a[:,0]==scenario)&(a[:,1]==speed);aa=a[mask];cc=c[mask];assert len(aa)==361
        frame=aa[:,2];time=frame/36.;truthpos=np.stack([np.full(361,2.5),.6*np.sin(3*time),np.full(361,-.35)],axis=1);truthomega=np.where(time<=5,speed,-speed)
        late=frame>=270
        def score(x):
            errpos=x[:,3:6]-truthpos;errw=x[:,10]-truthomega
            return {'ready_all':int(x[:,14].sum()),'ready_last_91':int(x[late,14].sum()),'position_rmse_m_all':float(np.sqrt(np.mean(np.sum(errpos**2,axis=1)))),'omega_rmse_rad_s_all':float(np.sqrt(np.mean(errw**2))),'position_rmse_m_last91':float(np.sqrt(np.mean(np.sum(errpos[late]**2,axis=1)))),'omega_rmse_rad_s_last91':float(np.sqrt(np.mean(errw[late]**2))),'original_speed_assertion_failures':int((abs(errw[late])>=.1).sum()),'original_x_assertion_failures':int((abs(errpos[late,0])>=.01).sum()) if speed!=0 else 0}
        rows.append({'scenario':scenario,'speed':speed,'frames':361,'baseline':score(aa),'candidate':score(cc),'changed_rows':int(np.any(aa!=cc,axis=1).sum()),'frame185':{'baseline':aa[185].tolist(),'candidate':cc[185].tolist()}})
transactions={}
for name in ['motion','recorded','lifecycle']:
    for variant in ['isolation','candidate']:
        p=r/f'{name}_{variant}_trace.jsonl';out=audit_trace(p,variant);out.pop('focus');transactions[name+'_'+variant]=out
        assert 'runtime error:' not in p.read_text() and 'ERROR: AddressSanitizer' not in p.read_text()
others={}
for name,n in [('recorded',17),('lifecycle',90)]:
    others[name]={v:(r/f'{name}_{v}_stdout.log').read_text() for v in ['isolation','candidate']}
    assert all('PASS' in s and str(n) in s for s in others[name].values()),others[name]
res={'status':'PASS_FIXED_FIXTURE_AUDIT','cases':18,'frames_per_variant':6498,'corrections_per_motion_variant':6480,'isolation_full_csv_exact_baseline':True,'cases_results':rows,'transaction_audits':transactions,'other_fixture_assertions':others,'file_hashes':{str(p.relative_to(w)):sha(p) for p in [w/'independent-aim-review/motion_guarded.csv',*(r/f'{n}_{v}_trace.jsonl' for n in ['motion','recorded','lifecycle'] for v in ['isolation','candidate'])]},'scope':['Original late-frame accuracy cutoffs reproduced without changing policy thresholds. RMSE is descriptive, not a new acceptance gate.','Synthetic truth is used only in this offline reviewer; real-image board identity remains unobserved.','FullP and fit reconstruction checked for every eligible trial; transaction continuation predictions are dynamic-only because fixture streams have no tracker_frame timestamp envelope.']}
(r/'independent_review/FIXTURE_CANDIDATE_REVIEW.json').write_text(json.dumps(res,indent=2)+'\n');print('PASS 18 cases /6498frames, isolation exact, controls preserved')
for x in rows:print(x['scenario'],x['speed'],'changed',x['changed_rows'],'ready',x['baseline']['ready_all'],x['candidate']['ready_all'],'late omega RMSE',x['baseline']['omega_rmse_rad_s_last91'],x['candidate']['omega_rmse_rad_s_last91'])
