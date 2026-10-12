"""Verify provenance, all shared output fields, and unchanged original internal priors."""
from pathlib import Path
import collections,gzip,hashlib,itertools,json,sys
import numpy as np
r=Path(__file__).resolve().parents[1];w=r.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def events(p):return [json.loads(s) for s in p.open() if s.startswith('{')]
seal=json.loads((r/'PREREPLAY_SEAL.json').read_text())
for p,h in seal['files'].items():assert sha(p)==h,p
assert (r/'INPUT_STREAMS.json').read_bytes()==(w/'association-transaction-candidate/INPUT_STREAMS.json').read_bytes(), 'fixed streams changed from T1'
entries=json.loads((r/'INPUT_STREAMS.json').read_text());assert len(entries)==12;rows=[]
for e in entries:
    d=r/'runs'/e['name'];paths={v:d/v for v in ['baseline','isolation','candidate']}
    if not all((p/'check.json').exists() for p in paths.values()):
        assert '--partial' in sys.argv,('incomplete',e['name']);continue
    checks={v:json.loads((p/'check.json').read_text()) for v,p in paths.items()}
    for v,p in paths.items():
        c=checks[v];assert c['ticks']==2501 and c['numeric_observation_frames']==900
        assert c['actor_sha256']==e['actor_sha256']==sha(Path(e['run'])/'actor.jsonl.gz')
        assert c['input_trace_sha256']==e['trace_sha256']
        assert c['responses_sha256']==sha(p/'responses.jsonl') and c['output_trace_sha256']==sha(p/'trace.jsonl')
        binary=(w/'association-shadow-audit/shadow_combined') if v=='baseline' else r/v
        assert c['binary_sha256']==seal['files'][str(binary)]==sha(binary)
    responses={v:[json.loads(s) for s in (p/'responses.jsonl').open()] for v,p in paths.items()}
    assert (paths['baseline']/'responses.jsonl').read_bytes()==(w/'association-transaction-candidate/runs'/e['name']/'baseline/responses.jsonl').read_bytes()
    assert (paths['baseline']/'trace.jsonl').read_bytes()==(w/'association-transaction-candidate/runs'/e['name']/'baseline/trace.jsonl').read_bytes()
    assert (paths['isolation']/'responses.jsonl').read_bytes()==(w/'association-transaction-candidate/runs'/e['name']/'isolation/responses.jsonl').read_bytes()
    assert responses['baseline']==responses['isolation'],('isolation changed output',e['name'])
    changed=collections.Counter();inputkeys=['status','clock_time_ns','time_s','frame_accepted','pose_estimated3d','frame_stats','completed_result_event','result_exposure_time_s']
    for a,b in zip(responses['baseline'],responses['candidate']):
        assert set(a)==set(b)
        for k in inputkeys:assert a[k]==b[k],(e['name'],'interface input changed',k)
        for k in a:
            if a[k]!=b[k]:changed[k]+=1
    traces={v:events(p/'trace.jsonl') for v,p in paths.items()}
    source=w/'association-shadow-audit/runs'/e['name']/'trace.jsonl'
    old={x['control_ns']:x for x in events(source) if x['event']=='tracker_frame'}
    for v,trace in traces.items():
        fs=[x for x in trace if x['event']=='tracker_frame'];assert len(fs)==900
        for x in fs:
            for k in ['exposure_ns','control_ns','own_q','armors2d','armors3d','lightbars']:assert x[k]==old[x['control_ns']][k],(e['name'],v,'inputdiff',k)
    baseline_frames=[x for x in traces['baseline'] if x['event']=='tracker_frame'];isolation_frames=[x for x in traces['isolation'] if x['event']=='tracker_frame'];assert baseline_frames==isolation_frames
    basepriors={(x['control_ns'],x['genre']):x for x in traces['baseline'] if x['event']=='association_shadow'}
    decisions=[x for x in traces['isolation'] if x['event']=='transaction_decision'];post={(x['control_ns'],x['genre']):x for x in traces['baseline'] if x['event']=='model_state'}
    for x in decisions:
        old=basepriors[(x['control_ns'],x['genre'])]
        assert x['prior_state']==old['state'] and x['prior_covariance']==old['P'] and x['prior_count']==old['count']
        t=x['trials'][0];p=post.get((x['control_ns'],x['genre']))
        if p:
            assert t['state']==p['state'] and t['count']==p['count'] and t['ready']==p['converged']
            assert np.array(t['covariance']).reshape(11,11).diagonal().tolist()==p['covdiag']
    row={'input':e['name'],'response_rows':2501,'exact_original_path_responses':True,'all_input_tracker_frames_unchanged':900,'original_full_prior_states_covariances_exact':len(decisions),'changed_candidate_fields':dict(changed),'checks':checks};rows.append(row);print(e['name'],len(decisions),dict(changed),flush=True)
result={'status':'PASS' if len(rows)==12 else 'PARTIAL_PASS','completed_streams':len(rows),'files_verified_against_prereplay_seal':len(seal['files']),'prereplay_seal_sha256':sha(r/'PREREPLAY_SEAL.json'),'input_streams_sha256':sha(r/'INPUT_STREAMS.json'),'rows':rows,'scope':'Every algorithm uses combined079a except candidate association; __old/__combined identify original camera-stream source. Original observed 2D and pose-estimated 3D and camera copied exactly, no GT input.'}
(r/'independent_review'/('REPLAY_ISOLATION_REVIEW.json' if len(rows)==12 else 'PARTIAL_REPLAY_ISOLATION_REVIEW.json')).write_text(json.dumps(result,indent=2)+'\n')
