"""Read-only evidence regression tests, not a new algorithm performance test."""
from pathlib import Path
import json,unittest,math
R=Path(__file__).resolve().parent;W=R.parent
class Evidence(unittest.TestCase):
 def test_full_output_identity(self):
  x=json.loads((R/'RESULT.json').read_text());self.assertEqual(x['status'],'PASS_2501_X_21_BYTE_EXACT_FROZEN_FAILED_CANDIDATE');self.assertEqual(x['responses'],2501);self.assertEqual(x['native_fields'],21);self.assertEqual(x['inference_calls'],0);self.assertTrue(x['baseline_model_events_equal'])
 def test_gain_clamp_bookkeeping(self):
  x=json.loads((R/'ANALYSIS.json').read_text());self.assertTrue(x['max_sum_verification_pass']);self.assertLess(x['max_selected_gain_update_sum_error'],1e-10);self.assertEqual(len(x['clamped_updates']),12)
 def test_actual_same_sensor_forward_projection(self):
  x=json.loads((R/'RECONSTRUCTED_234.json').read_text());self.assertEqual(x['max_forward_projection_vs_logged_innovation_error_px'],0);self.assertEqual(x['eligible_same_BLUE_measurement_count'],1)
  for v in ['t2','candidate']:
   self.assertFalse(x['variants'][v]['logged_consistent']);self.assertGreater(x['variants'][v]['post_all_updates_residuals'][0]['energy_residual_squared_over_R'],13.2767041359876)
 def test_one_frame_ground_truth_evaluation_only(self):
  x=json.loads((R/'TRUE_PROJECTION_234.json').read_text());a=next(r for r in x['detection_comparisons']if r['detector_color']==2);self.assertEqual(a['best_single_frame_evaluation_match']['physical_plate_index'],1);self.assertAlmostEqual(a['best_single_frame_evaluation_match']['coordinate_RMS_px'],1.9206544938650452,places=10)
 def test_do_not_blanket_rollback_inconsistent_updates(self):
  x=json.loads((R/'RECONSTRUCTED_234.json').read_text());r=next(a for a in x['blanket_inconsistency_rollback_counterevidence']if a['variant']=='t2'and not a['correction_consistent']);self.assertEqual(r['n'],35);self.assertEqual(r['updates_closer_to_GT'],21);self.assertLess(r['posterior_omega_rmse_rad_s'],r['prior_omega_rmse_rad_s'])
 def test_preserve_all_four_known_t1_legal_reversal_failures(self):
  rows=json.loads((W/'association-transaction-candidate/LEGAL_REVERSAL_TRANSIENT.json').read_text());lookup={(r['scenario'],r['variant']):r for r in rows}
  for scenario in [0,1,3,4]:
   self.assertEqual(lookup[(scenario,'baseline')]['first_post_reversal_positive_omega_frame'],187);self.assertEqual(lookup[(scenario,'candidate')]['first_post_reversal_positive_omega_frame'],193)
 def test_t2_prior_guard_preserves_those_legal_recoveries(self):
  rows=json.loads((W/'association-trusted-prior-candidate/TRANSIENT_COMPARISON.json').read_text())
  for scenario in [0,1,3,4]:
   r=next(x for x in rows if x['scenario']==scenario and x['initial_speed']<0);self.assertEqual(r['correct_sign_delay_frames'],0);self.assertEqual(r['baseline']['first_correct_sign_frame'],187);self.assertEqual(r['candidate']['first_correct_sign_frame'],187)
if __name__=='__main__':unittest.main(verbosity=2)
