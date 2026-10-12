import json, hashlib, pathlib, collections, datetime
P=pathlib.Path(__file__).resolve().parents[1]
R=P/'independent_review'
def sha(p):
 h=hashlib.sha256()
 with open(p,'rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return h.hexdigest()
def read(s):return json.loads((P/s).read_text())
seal=read('PREREPLAY_SEAL.json')
for p,h in seal['files'].items(): assert sha(p)==h,p
reports=['SOURCE_CONTRACT_REVIEW','HELPER_MATH_REVIEW','SELECTOR_REVIEW','REPLAY_ISOLATION_REVIEW','TRANSACTION_LOG_REVIEW','FIXTURE_CANDIDATE_REVIEW','TRANSIENT_QUALIFICATION_REVIEW','DYNAMIC_METRIC_REVIEW','FORMAL_ACTOR_REVIEW']
for n in reports: assert read('independent_review/'+n+'.json')['status'].startswith('PASS'),n
assert sha(P/'source/module/tracker/model/robot.cpp')=='4e7ac62e766f2f6b045f7cc94be8bc4c590ca1475d64519d2533a462dc1ef75e'
assert sha(P/'source/module/tracker/association_transaction.hpp')=='bbde3ed785d47c4c46c2356960ace782ccce06a076c30212e92e672957432faa'
assert sha(P/'formal_actor/rmcs_formal_candidate')=='e69fbb9eb39bb421458ada703656d7d83446fe0f749fa5bdf28ac612d397e795'
assert '7355' in (P/'README.md').read_text() and '7354' in (P/'README.md').read_text(), 'README denominator distinction pending'
for review,report,key in [('DYNAMIC_METRIC_REVIEW','DYNAMIC_COMPARISON.json','dynamic_report_sha256'),('TRANSIENT_QUALIFICATION_REVIEW','TRANSIENT_COMPARISON.json','comparison_sha256')]:
 assert read('independent_review/'+review+'.json')[key]==sha(P/report)
tr=read('independent_review/TRANSACTION_LOG_REVIEW.json'); fx=read('independent_review/FIXTURE_CANDIDATE_REVIEW.json')
counts=collections.Counter()
for row in tr['rows']:
 assert sha(P/row['path'])==row['trace_sha256']
 counts.update(row['counts'])
for name,row in fx['transaction_audits'].items():
 assert sha(P/(name+'_trace.jsonl'))==row['trace_sha256']
 counts.update(row['counts'])
rawfiles=[f for sub in ['runs','formal_actor'] for f in (P/sub).rglob('*') if f.is_file()]
core=[f for f in P.iterdir() if f.is_file() and f.name not in ['package_checkpoint.py']]
core += [P/'source/module/tracker/model/robot.cpp',P/'source/module/tracker/association_transaction.hpp']
core += [f for f in (P/'tests').rglob('*') if f.is_file()] if (P/'tests').exists() else []
core += rawfiles
# Bind actual original files, without rewriting upstream evidence or making a self-referential hash.
art={str(f.relative_to(P)):sha(f) for f in sorted(set(core))}
reviews={str(f.relative_to(P)):sha(f) for f in sorted(R.iterdir()) if f.is_file() and f.name!='FINAL_REVIEW_SIGNOFF.json'}
out={
'decision':'QUALIFY_T2_FOR_BOUNDED_CONTROLLED_CLOSED_LOOP',
'utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),
'algorithm_and_fixed_input_qualification':True,
'formal_native_interface_qualification':True,
'production_deployment_approval':False,
'closed_loop_scoring_started_by_reviewer':False,
'candidate':{'robot_sha256':sha(P/'source/module/tracker/model/robot.cpp'),'helper_sha256':sha(P/'source/module/tracker/association_transaction.hpp'),'formal_binary_sha256':sha(P/'formal_actor/rmcs_formal_candidate')},
'prereplay_seal_sha256':sha(P/'PREREPLAY_SEAL.json'),
'preregistered_frozen_files_rehashed':len(seal['files']),
'preserved_T1_signoff_sha256':read('independent_review/SOURCE_CONTRACT_REVIEW.json')['T1_signoff_sha256'],
'passed_counts':{'independent_correlated_covariance_cases':200,'independent_scale_cases':6,'invalid_covariance_cases':5,'pareto_score_sets':2801,'ASan_UBSan_checks':33,'dynamic_streams':12,'dynamic_variants':36,'baseline_isolation_response_pairs':30012,'original_full_prior_states_and_covariances':7355,'dynamic_all_genre_transactions_per_variant':7355,'dynamic_main_genre4_corrections_per_variant':7354,'actual_dynamic_substitutions':47,'motion_frames_per_variant':6498,'motion_corrections_per_variant':6480,'reversal_combinations_without_added_delay':12,'recorded_assertions_per_variant':17,'lifecycle_assertions_per_variant':90,'formal_input_png_hashes':901,'formal_real_inference_frames_per_variant':900,'formal_ticks_per_variant':2501,'formal_protocol_requests_per_variant':15},
'all_transaction_audit_counts':dict(counts),
'maximum_trial_motion_relative_error':max([r['max_relative_motion_reconstruction_error'] for r in tr['rows']]+[r['max_relative_motion_reconstruction_error'] for r in fx['transaction_audits'].values()]),
'formal_response_scope':{'baseline_isolation_full_21_fields_equal':True,'formal_numeric_functional_fields_equal':18,'formal_numeric_distinct_fields':['runner_identity','detector_executed','inference_calls'],'outer_envelope_fields_not_in_native_response':['episode','control_time_ns','should_control']},
'qualified_claims':['The prior-only qualification implements exactly the prospectively registered T2 delta, with no GT/future data, threshold reweighting or change to original recovery.', 'Independent same-prior, full covariance, same accepted observation, unique Pareto choice, complete commit and causal prior-consistency reconstruction pass.', 'All fixed original T1 legal-reversal counterexamples are exactly baseline in T2; known failure-chain benefit is preserved on archived input.', 'Author formal real-detector outputs agree with qualified numeric functional outputs on one original stream; reviewer did not rerun actors or rendering.'],
'preserved_adverse_evidence':{'known_reversing_stream_new_reset_s':13.87,'baseline_T1_T2_total_in_correction_resets':[14,0,3],'original_fixture_accuracy_assertion_failures':1406,'original_fixture_late_readiness_failures':2,'worse_dynamic_metrics':read('independent_review/DYNAMIC_METRIC_REVIEW.json')['worse_metric_components']},
'deviations_and_limits':read('independent_review/FORMAL_ACTOR_REVIEW.json')['required_deviation']+['Protocol smoke is 15 requests, not 15 seconds.', 'Minimal module recompilation/relink, not full clean build. No pre-existing historical per-object hash list has been established; current reused-object identities and provenance must be explicitly bound for execution.', 'No new closed-loop hit-rate, production, hardware, persistent external occlusion, calibrated uncertainty, physical plate identity, cross-machine or real-time deadline qualification.', 'Legacy late-death scoring-window boundary validator is not repaired by this work; future execution must preserve and disclose its conservative boundary.'],
'required_before_closed_loop_scoring':['Freeze exact formal candidate/source/config/model role and resolved runtime dependencies; qualify the outer actor, control/UID interface and deterministic short entry.', 'Preregister unchanged original six-case plan, seed131071, 3.5m, scoring physics optical/fire transport and both old raw comparison columns before obtaining scores.', 'Per-run before/after identity checks and complete raw evidence for every terminal case; retain worse/failure outcomes without retuning or selecting by score.'],
'bound_artifacts':art,
'independent_review_files':reviews}
p=R/'FINAL_REVIEW_SIGNOFF.json'
with p.open('x') as f:json.dump(out,f,ensure_ascii=False,indent=2);f.write('\n')
print(json.dumps({'decision':out['decision'],'signoff_path':str(p),'signoff_sha256':sha(p),'artifacts':len(art),'reviews':len(reviews),'total_transaction_counts':dict(counts)},ensure_ascii=False))
