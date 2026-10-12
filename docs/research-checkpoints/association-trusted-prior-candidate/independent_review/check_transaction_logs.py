"""Independent offline mathematical audit. Does not run actors, render, or alter evidence."""
from pathlib import Path
import json,hashlib,math,sys,collections
import numpy as np
R=Path(__file__).resolve().parents[1];W=R.parent
sys.path.insert(0,str(W/'association-shadow-audit'))
from association_policy import optical_points
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def load_events(p):
    return [json.loads(s) for s in p.open() if s.startswith('{')]
def validP(P):
    P=np.asarray(P).reshape(11,11);eps=11*np.finfo(float).eps
    if not np.isfinite(P).all() or np.max(abs(P-P.T))>eps*np.max(abs(P)):return False
    e=np.linalg.eigvalsh((P+P.T)/2)
    return bool(e[0]>eps*e[-1])
def pixels(t,e):
    assert e['genre']==4,e['genre']
    xyz=optical_points(t['state'],e['camera_q'],e['camera_p'])
    p=xyz.astype(np.float32).astype(float)
    x=p[...,0]/p[...,2];y=p[...,1]/p[...,2];r2=x*x+y*y;k1,k2,p1,p2,k3=e['D']
    radial=1+k1*r2+k2*r2*r2+k3*r2*r2*r2
    xd=x*radial+2*p1*x*y+p2*(r2+2*x*x);yd=y*radial+p1*(r2+2*y*y)+2*p2*x*y
    K=np.asarray(e['K']).reshape(3,3)
    uv=np.stack([K[0,0]*xd+K[0,2],K[1,1]*yd+K[1,2]],axis=-1).astype(np.float32).astype(float)
    return uv.reshape(8,2,2),xyz.reshape(8,2,3)
def validscore(t):return t['fit'] is not None and t['motion'] is not None and math.isfinite(t['fit']) and math.isfinite(t['motion']) and min(t['fit'],t['motion'])>=0
def dominate(a,b):return validscore(a) and validscore(b) and a['fit']<b['fit'] and a['motion']<b['motion']
def audit_trace(path,variant):
    counts=collections.Counter();maxmotion=maxfit=0.;minmargin=math.inf;focus=[]
    events=load_events(path);frames={e['control_ns']:e for e in events if e['event']=='tracker_frame'}
    transactions=[e for e in events if e['event']=='transaction_decision'];prev=None;stateerr=coverr=0.
    for e in transactions:
        counts['transactions']+=1
        assert isinstance(e['prior_consistent'],bool)
        if not e['prior_consistent']:
            counts['unsupported_priors_original_only']+=1
            assert len(e['trials'])==1 and e['chosen']==0 and e['suggested']==0
        if e['prior_count']==0:assert not e['prior_consistent']
        s=np.array(e['prior_state']);P=np.array(e['prior_covariance']).reshape(11,11);trials=e['trials'];assert 1<=len(trials)<=4
        counts['trials']+=len(trials);assert all(0<=t['anchor']<4 for t in trials[1:]);assert len(set(t['anchor'] for t in trials))==len(trials)
        for i,t in enumerate(trials):
            st=np.array(t['state']);postP=np.array(t['covariance']).reshape(11,11)
            assert st.shape==(11,) and np.isfinite(st).all() and np.isfinite(postP).all()
            assert t['accepted_mask']==[b['accepted'] for b in t['bars']]
            if t['regular']:assert t['count']==e['prior_count']+1
            if validscore(t):
                counts['eligible_scores']+=1
                assert e['prior_count']>=10 and e['prior_consistent'] and t['regular'] and t['valid_fit'] and validP(P) and validP(postP)
                assert t['accepted_mask']==trials[0]['accepted_mask']
                if i:assert [(b['upper'],b['lower']) for b in t['bars']]==[(b['upper'],b['lower']) for b in trials[0]['bars']]
                d=st-s;d[6]=math.atan2(math.sin(d[6]),math.cos(d[6]));cost=float(d@np.linalg.solve((P+P.T)/2,d))
                err=abs(cost-t['motion'])/max(1e-12,abs(t['motion']));maxmotion=max(maxmotion,err);assert err<1e-7,(path,e['control_ns'],'motion',cost,t['motion'],err)
                uv,xyz=pixels(t,e);fit=0.
                for b in t['bars']:
                    if not b['accepted']:continue
                    idx=b['id'];assert np.isfinite(uv[idx]).all() and (xyz[idx,:,2]>0).all()
                    d=np.array([b['upper'],b['lower']])-uv[idx];fit+=float(np.sum(d*d)/e['R'])
                err=abs(fit-t['fit']);maxfit=max(maxfit,err/max(1,abs(t['fit'])));assert err<=2e-4+2e-6*max(1,abs(t['fit'])),(path,e['control_ns'],'fit',fit,t['fit'])
        eligible=[i for i in range(1,len(trials)) if dominate(trials[i],trials[0])]
        winners=[i for i in eligible if all(i==j or dominate(trials[i],trials[j]) for j in eligible)]
        assert len(winners)<=1;selected=winners[0] if winners else 0
        assert e['suggested']==selected and e['chosen']==(0 if variant=='isolation' else selected)
        if selected:
            counts['suggested_substitutions']+=1
            margin=min((trials[0][k]-trials[selected][k])/max(1,abs(trials[0][k])) for k in ['fit','motion']);minmargin=min(minmargin,margin)
        if e['chosen']:counts['actual_substitutions']+=1
        if e['control_ns'] in [4950000000,6590000000,6620000000]:focus.append(e)
        if prev and e['prior_count']==prev['trials'][prev['chosen']]['count'] and e['prior_count']>0 and e['genre']==prev['genre'] and e['control_ns'] in frames and prev['control_ns'] in frames:
            prior=prev['trials'][prev['chosen']];dt=(frames[e['control_ns']]['exposure_ns']-frames[prev['control_ns']]['exposure_ns'])*1e-9
            assert 0<dt<=.25
            x=np.array(prior['state']);x[:3]+=dt*x[3:6];x[6]=math.atan2(math.sin(x[6]+dt*x[7]),math.cos(x[6]+dt*x[7]));x[:3]=np.clip(x[:3],[-15,-15,-2],[15,15,2]);x[3:6]=np.clip(x[3:6],[-10,-10,-1],[10,10,1]);x[7]=np.clip(x[7],-8*math.pi,8*math.pi)
            F=np.eye(11);F[0,3]=F[1,4]=F[2,5]=F[6,7]=dt
            Q=np.diag([1e-4,1e-4,1e-8,2e-1,2e-1,1e-8,1e-4,2e-1,1e-8,1e-8,1e-8]);p=F@np.array(prior['covariance']).reshape(11,11)@F.T+Q
            se=float(np.max(abs(x-s)));pe=float(np.max(abs(p-P)));stateerr=max(stateerr,se);coverr=max(coverr,pe)
            assert se<1e-10 and pe<1e-10,(path,e['control_ns'],'whole_commit_prediction',se,pe)
            counts['whole_state_covariance_continuations']+=1
        if prev and (frames or path.name.startswith('motion_')) and e['genre']==prev['genre']:
            previous=prev['trials'][prev['chosen']]
            if e['prior_count']==previous['count'] and e['prior_count']>0:
                expected=False
                if previous['regular']:
                    uv,_=pixels(previous,prev)
                    energies=[float(np.sum((np.array([b['upper'],b['lower']])-uv[b['id']])**2)/prev['R']) for b in previous['bars'] if b['accepted']]
                    assert energies
                    expected=all(math.isfinite(v) and v<=13.2767041359876 for v in energies)
                assert e['prior_consistent']==expected,(path,e['control_ns'],'prior flag is not previous actual posterior')
                counts['previous_actual_consistency_recomputed']+=1
        prev=e
    return {'counts':dict(counts),'max_relative_motion_reconstruction_error':maxmotion,'max_scaled_fit_reconstruction_error':maxfit,'min_relative_selection_margin':minmargin if math.isfinite(minmargin) else None,'max_committed_state_prediction_error':stateerr,'max_committed_covariance_prediction_error':coverr,'trace_sha256':sha(path),'focus':focus}
if __name__=='__main__':
    rows=[]
    paths=[Path(p).resolve() for p in sys.argv[1:]] if len(sys.argv)>1 else sorted((R/'runs').glob('*/*/trace.jsonl'))
    for p in paths:
        if p.parent.name not in ['candidate','isolation']:continue
        assert (p.parent/'check.json').exists(),('unfinished',p)
        out=audit_trace(p,p.parent.name);rows.append({'path':str(p.relative_to(R)),**out});print(p.parent.parent.name,p.parent.name,out['counts'],flush=True)
    summary={'status':'PASS_OFFLINE_TRANSACTION_RECONSTRUCTION','rows':rows,'source_sha256':sha(R/'source/module/tracker/model/robot.cpp'),'helper_sha256':sha(R/'source/module/tracker/association_transaction.hpp'),'limits':['Fit independently reconstructed with the same float32 endpoint/pixel boundary, without executing native code; numeric tolerance is audit-only and does not enter candidate selection.','Continuous post-state/post-covariance commits checked via next prior prediction; final or reset-ending commits also require source/fixture checks.']}
    (R/'independent_review/TRANSACTION_LOG_REVIEW.json').write_text(json.dumps(summary,indent=2)+'\n')
