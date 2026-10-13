"""Separate the generic helper grid from actual original-controller branches."""
from pathlib import Path
import json, math, collections, hashlib, datetime
D=Path(__file__).resolve().parent;T=D.parent
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
inp=D/'T3A_FAILURE_ROOT_DIAGNOSTIC.json';snap=T/'t3a/failure_diagnosis/baseline_snapshots.tsv'
root=json.loads(inp.read_text());lines={s[0]:s for line in snap.read_text().splitlines() if (s:=line.split())}
rows=[];counts=collections.Counter()
for r in root['rows']:
 di=[2.,3.5,6.].index(r['distance']);ri=[.2,.4].index(r['radius']);oi=[-12.1,-11.9,-2*math.pi,0.,2*math.pi,11.9,12.1].index(r['omega'])
 grid=((((di*2+ri)*7+oi)*24+r['phase_index'])*2+r['geometry'])*7+r['velocity_index']+1
 s=lines[str(grid)+'_grid'];boundary=s[1]=='1' and s[2]=='1'
 counts[(boundary,r['dense_classification'])]+=1
 rows.append({'grid_index':grid,'original_controller_boundary_branch':boundary,'helper_failure_diagnostic_class':r['dense_classification'],'helper_at_output_signed_plane_distance_derivative_m_s':r['at_output_fly_time']['signed_plane_distance_derivative_m_s']})
seal=T/'t3a/MECHANISM_PRETEST_SEAL.json'
for p,h in json.loads(seal.read_text())['files'].items():assert H(T.parent/p)==h,p
out={'decision':'T3A_GENERIC_HELPER_MECHANISM_TEST_FAILED_REQUIRES_SEPARATE_REVISION','created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'counts':[{'original_controller_boundary_branch':k[0],'diagnostic_class':k[1],'n':v} for k,v in sorted(counts.items())],'rows':rows,'limits':['The grid directly tests helper(seed=d/22.5, offset=+/-0.4). This is not the complete T3A controller which seeds from its original boundary iteration.','68 of the234 failed helper test inputs have original-controller boundary selection;24 are coarse-oracle omissions and44 retain dense numerical failure. These are NOT44 proven actual-candidate controller failures.','The omega-zero translating example diagnoses a missing moving-surface relative-entry condition in the generic helper but original120-degree selection is direct at that state.','Both original234 and refined80/154 result are retained; no original test tolerances, matching interval, controller source or reported score were changed.','The dense search is diagnostic numerical evidence, not certified interval exclusion of every possible tangent root.'],'files':{str(p.relative_to(T)):H(p) for p in [inp,snap,seal,T/'t3a/test_build/baseline_result.log',T/'t3a/failure_diagnosis/result.log',T/'t3a/failure_diagnosis/CROSSING_DIAGNOSIS.json']},'script_sha256':H(__file__)}
p=D/'T3A_FAILURE_SCOPE_REVIEW.json';p.open('x').write(json.dumps(out,indent=2)+'\n');print(json.dumps({k:v for k,v in out.items() if k!='rows'},indent=2));print('sha256',H(p))
