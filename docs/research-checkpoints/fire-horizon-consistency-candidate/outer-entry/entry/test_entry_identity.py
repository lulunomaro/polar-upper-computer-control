"""Offline identity assertions. No actor execution, rendering or state changes."""
from pathlib import Path
import hashlib,json,unittest
P=Path(__file__).resolve().parent;B=P.parent/'autoaim-t2-stage1-regression'
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
R=lambda p:json.loads(Path(p).read_text())
class EntryIdentity(unittest.TestCase):
 def test_exact_two_cases_and_qualification(self):
  p=R(P/'registration/T3B_REGRESSION_PLAN.json');old=R(B/'registration/T2_REGRESSION_PLAN.json');self.assertEqual(p['formal_cases_unchanged'],[old['formal_cases_unchanged'][i] for i in (2,4)]);self.assertEqual(p['native_case_unchanged'],old['native_case_unchanged']);self.assertEqual(p['native_repeats'],2);self.assertEqual(p['formal_order'],[c['pair_id'] for c in p['formal_cases_unchanged']]);self.assertEqual(R(P/'runtime/registration/matrix.json'),p['formal_cases_unchanged'])
 def test_role_only_validator_change(self):
  self.assertEqual((P/'validate_saved_dynamic_episode.py').read_text(),(B/'validate_saved_dynamic_episode.py').read_text().replace("('t2_trusted_prior',)","('t3b_incoming_intercept',)"))
 def test_role_only_registry_change(self):
  self.assertEqual((P/'runtime/benchmark/registry.py').read_text(),(B/'runtime/benchmark/registry.py').read_text().replace('VARIANTS = ("dynamic_t2_trusted_prior",)','VARIANTS = ("dynamic_t3b_incoming_intercept",)'))
 def test_fixture_byte_exact(self):
  for rel in R(P/'registration/T3B_REGRESSION_PLAN.json')['immutable_algorithmic_files']:self.assertEqual(H(P/'runtime'/rel),H(B/'runtime'/rel),rel)
 def test_macro_off_binary_and_inputs(self):
  m=R(P/'FORMAL_ACTOR_BINDING.json');self.assertEqual(H(m['binary']),m['binary_sha256']);self.assertEqual(m['binary_sha256'],'8bef53f30e09a5349ce0811c55e7eb0c164b10a9d203ab065ef6d0ed135f3ca3');self.assertEqual(len(m['compiled_translation_units']),2)
  for row in m['compiled_translation_units']:self.assertFalse(any(any(x in arg for x in ('TRACE','PRESERVE_ORIGINAL','DIAGNOSTIC')) for arg in row['compile']))
  for path,h in m['files'].items():self.assertEqual(H(path),h,path)
 def test_unmodified_auditors(self):
  for rel in ['run_dynamic_stage1.py','audit_dynamic_contact_sensitivity.py','independent_auditors/verify_uid_lifecycle_evidence_v3.py','fire_archive_review/audit.py']:
   self.assertEqual(H(P/rel),H(B/rel),rel)
 def test_t2_only_baseline(self):
  p=R(P/'registration/T3B_REGRESSION_PLAN.json');self.assertEqual(H(B/'headless_rebuild/build/rmcs_t2_candidate'),p['baseline_actor_sha256']);self.assertEqual(H(B/'runtime/registration/EXECUTION_LOCK.json'),p['baseline_execution_lock_sha256']);self.assertEqual(H(B.parent/'autoaim-t2-stage1-analysis/RESULTS_FINAL.json'),p['original_t2_results_sha256'])
 def test_assets_unchanged_beyond_actor(self):
  p=R(P/'runtime/configs/t3b_incoming_intercept_spec.json');b=R(B/'runtime/configs/t2_trusted_prior_spec.json');self.assertEqual({k:v for k,v in p['sha256'].items() if k!='binary'},{k:v for k,v in b['sha256'].items() if k!='binary'});self.assertEqual(p['environment'],b['environment']);self.assertEqual(p['adapter_contract'],b['adapter_contract']);self.assertEqual(p['runtime_mode_contents'],b['runtime_mode_contents'])
if __name__=='__main__':unittest.main(verbosity=2)
