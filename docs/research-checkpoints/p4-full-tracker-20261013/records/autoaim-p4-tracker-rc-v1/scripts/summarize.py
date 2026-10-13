if not __debug__:raise SystemExit('Refuses -O/-OO')
from pathlib import Path
import json
R=Path(__file__).resolve().parents[1]
x=json.loads((R/'EVALUATION_RESULT.json').read_text());rows=[]
for s in x['streams']:
 b,c='t2','candidate';g=s['geometry'];o=s['omega'];z=s['controls'];loss=sorted(set(z[b]['opportunity_ns']['full4_cache'])-set(z[c]['opportunity_ns']['full4_cache']))
 rows.append({'stream':s['stream'],'all_gates_pass':s['decision']['all_pass'],'failed_gates':s['decision']['failed'],'exposure_rmse_m':{v:g['exposure'][v]['set']['four_center_rms_m']['rmse']for v in [b,c]},'forecast_rmse_m':{v:g['fixed_t2_horizon'][v]['set']['four_center_rms_m']['rmse']for v in [b,c]},'omega_independent_rmse_rad_s':{v:o[v]['independent']['rmse']for v in [b,c]},'omega_baseline_rmse_rad_s':{v:o[v]['baseline_opportunities']['rmse']for v in [b,c]},'full4_control_losses_ns':loss,'tracking_control_losses_ns':sorted(set(z[b]['opportunity_ns']['tracking'])-set(z[c]['opportunity_ns']['tracking'])),'worse_recoveries':[{'reversal_ns':a['reversal_ns'],'baseline_delay_s':a['delay_s'],'candidate_delay_s':d['delay_s']}for a,d in zip(o[b]['recovery'],o[c]['recovery'])if a['delay_s']is not None and(d['delay_s']is None or d['delay_s']>a['delay_s']+1e-9)],'initial_instances':{v:z[v]['initial_instances']for v in [b,c]},'committed_internal_resets':{v:z[v]['selected_committed_reinitializations']for v in [b,c]}})
with(R/'SUMMARY.json').open('x')as f:json.dump({'status':x['status'],'all_gate_pass_streams':sum(y['all_gates_pass']for y in rows),'all_streams':len(rows),'rows':rows,'scope':'Old-data numeric integrated P4; no new detector inference/image-chain/closed-loop/hardware qualification. All full4 losses are prediction-shape coverage, not automatically tracking loss.'},f,indent=2);f.write('\n')
