"""Whole registered worse intervals, using saved rows only; no new selection gate."""
if not __debug__:raise SystemExit('Refuses -O/-OO')
from pathlib import Path
import json,gzip,csv,hashlib
R=Path(__file__).resolve().parent;C=R.parent/'autoaim-p4-tracker-rc-v1';x=json.loads((R/'RESULT.json').read_text());out=R/'recovery_tables'
if out.exists():raise SystemExit('Output exists')
out.mkdir();manifest=[]
for s in x['streams']:
 if not s['worse_recovery_intervals']:continue
 rows=json.load(gzip.open(R/'outputs'/(s['stream']+'_ROWS.json.gz'),'rt'));om={v:{z['exposure_ns']:z for z in json.load(gzip.open(C/'results'/s['stream']/(v+'_OMEGA_ROWS.json.gz'),'rt'))}for v in ['t2','candidate']}
 for iv in s['worse_recovery_intervals']:
  b=iv['baseline'];p=out/(s['stream']+'_'+str(b['reversal_ns'])+'.csv');fields=['exposure_ns','control_ns','transition','rc_init','r0_init','truth_omega','r0_omega','rc_omega','r0_abs_error','rc_abs_error','r0_delta_omega','rc_delta_omega','r0_consistent','rc_consistent','actual_pixel_displacement_px','actual_relative_height_change','frontend_reason','init_table_reason','r0_association','rc_association'];saved=[]
  with p.open('x',newline='')as f:
   w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
   for z in rows:
    ns=z['exposure_ns']
    if not b['reversal_ns']<ns<b['interval_end_ns']:continue
    r={k:z[k]for k in fields if k in z};r.update(rc_init=z['rc_authoritative_init'],r0_init=z['r0_authoritative_init'],r0_omega=om['t2'].get(ns,{}).get('omega'),rc_omega=om['candidate'].get(ns,{}).get('omega'),r0_association=json.dumps(z['r0_association']),rc_association=json.dumps(z['rc_association']));w.writerow(r);saved.append(ns)
  assert saved==iv['exposure_rows'];manifest.append({'path':str(p.relative_to(R)),'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'rows':len(saved),'interval':iv})
with(out/'MANIFEST.json').open('x')as f:json.dump({'scope':'All three registered worse recovery intervals in full. CSV is a view of frozen recorded data. Blank omega is missing corrected-state coverage, not zero.','files':manifest},f,indent=2)
print([(z['path'],z['rows'])for z in manifest])
