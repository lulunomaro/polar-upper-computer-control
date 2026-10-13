from pathlib import Path
import json,hashlib
R=Path(__file__).resolve().parent;P=R.parent/'autoaim-observation-conditioned-numeric-v1';p=P/'runs/development03/candidate/events.jsonl';selected=[];speculative=[]
for line in p.open():
 try:x=json.loads(line)
 except ValueError:continue
 if x.get('reason')=='reinit_zero_accepted_corrections':
  (selected if x.get('event')=='model_correction_commit'else speculative).append(x)
r=json.loads((P/'EVALUATION_RESULT.json').read_text())['streams'][0];assert len(selected)==1 and selected[0]['control_ns']==8530000000 and selected[0]['omega_after']==0 and selected[0]['update_count']==0
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
x={'status':'SEMANTIC_CORRECTION_ORIGINAL_FREEZE_UNMODIFIED','previous_expression_needs_correction':'accepted_initializations=1 cannot be interpreted as no additional internal reinitialization','external_event_counter':r['exposure']['candidate']['accepted_initializations'],'selected_internal_reinitializations':selected,'uncommitted_speculative_reinitializations_not_actual_state':speculative,'why':'Existing evaluation counts model_initialization events only. RobotModel successful internal init increments basis and resets count/omega within the same instance. It is an actual filter lifecycle discontinuity, not only a harmless gauge rename.','no_claim_of_external_unlock':r['native_comparison'][1]['tracking_transitions'],'qualification':'Registered coverage/generation gate remains failed; no retrospective per-generation GT phase alignment allowed. Rate improvement alone is not qualification.','source_hashes':{'original_source_freeze':sha(P/'SOURCE_FREEZE.json'),'events':sha(p),'original_evaluation':sha(P/'EVALUATION_RESULT.json')}}
(R/'CLARIFICATION.json').open('x').write(json.dumps(x,indent=2)+'\n')
