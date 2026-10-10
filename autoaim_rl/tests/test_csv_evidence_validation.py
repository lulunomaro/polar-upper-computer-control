import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'validate_csv_evidence.py'
SPEC = importlib.util.spec_from_file_location('csv_evidence', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class CsvEvidenceTests(unittest.TestCase):
    def audit(self, text, basis='bag_ns', **kwargs):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'input.csv'
            path.write_text(text, encoding='utf-8')
            return MODULE.audit_csv(path, basis, **kwargs)

    def test_integer_precision_and_rate(self):
        result = self.audit('bag_ns\n1790325540459524651\n1790325540459524652\n1790325540459524654\n')
        stamps = result['timestamps']['bag_ns']
        self.assertEqual(stamps['first_to_last_ns'], 3)
        self.assertEqual(stamps['median_positive_delta_ns'], {'numerator': 3, 'denominator': 2})
        self.assertEqual(stamps['mean_rate_hz'], 2e9 / 3)
        self.assertFalse(result['readiness']['accepted_for_rl_or_deployment'])

    def test_malformed_nan_and_missing_stamps(self):
        result = self.audit('bag_ns,x\n1,0\nNaN,0\ninvalid,0\n,0\n2.5,0\ninf,0\n0,0\n')
        stamps = result['timestamps']['bag_ns']
        self.assertEqual([stamps[x] for x in ('valid','nonfinite','invalid','missing','finite')], [1,2,3,1,3])
        self.assertIsNone(stamps['mean_rate_hz'])

    def test_duplicate_and_nonmonotonic(self):
        summary = self.audit('bag_ns\n10\n20\n20\n15\n10\n')['timestamps']['bag_ns']
        self.assertEqual(summary['duplicate_values'], 2)
        self.assertEqual(summary['adjacent_equal'], 1)
        self.assertEqual(summary['nonmonotonic_transitions_between_valid_rows'], 2)
        self.assertIsNone(summary['mean_rate_hz'])

    def test_no_sampling_across_invalid_rows(self):
        result = self.audit('bag_ns,x\n1,0\n,0\n3,0\n')['timestamps']['bag_ns']
        self.assertEqual(result['positive_adjacent_delta_count'], 0)

    def test_explicit_time_basis_no_fallback(self):
        result = self.audit('bag_ns,ros_stamp_ns\n100,10\n200,30\n', basis='ros_stamp_ns')
        self.assertEqual(result['selected_time_basis'], 'ros_stamp_ns')
        self.assertEqual(result['timestamps']['bag_ns']['first_to_last_ns'], 100)
        self.assertEqual(result['timestamps']['ros_stamp_ns']['first_to_last_ns'], 20)
        result = self.audit('bag_ns\n1\n2\n', basis='ros_stamp_ns')
        self.assertEqual(result['schema']['missing_required_columns'], ['ros_stamp_ns'])
        with self.assertRaises(ValueError):
            self.audit('t\n1\n', basis='t')

    def test_fire_enum_is_never_boolean(self):
        result = self.audit('bag_ns,fire\n1,0\n2,2\n3,2\n')
        self.assertEqual(result['flags']['fire']['raw_counts'], {'0':1,'2':2})
        self.assertNotIn('true', result['flags']['fire'])

    def test_boolean_strings_and_unknown_enum(self):
        result = self.audit('bag_ns,output_enabled,output_active\n1,false,0\n2,true,1\n3,TRUE,2\n4,0,0\n')
        self.assertEqual(result['flags']['output_enabled']['true'], 2)
        self.assertEqual(result['flags']['output_active']['unknown'], 1)
        self.assertEqual(result['output_disabled_segments'], [
            {'first_data_row':1,'last_data_row':1,'rows':1},
            {'first_data_row':4,'last_data_row':4,'rows':1}])

    def test_all_disabled(self):
        result = self.audit('bag_ns,output_enabled\n1,0\n2,0\n')
        self.assertEqual(result['output_disabled_segments'][0]['rows'],2)
        self.assertIn('output_disabled_evidence', [v['code'] for v in result['violations']])

    def test_duplicate_headers_and_row_width(self):
        result = self.audit('bag_ns,x,x\n1,2\n2,3,4,5\n')
        self.assertEqual(result['schema']['malformed_rows'], 2)
        self.assertIn('duplicate_column_names', [v['code'] for v in result['violations']])

    def test_units_and_provenance_not_inferred(self):
        result = self.audit('bag_ns,yaw\n1,0.1\n', required_columns=['diagnostics'], source_claim='operator description')
        self.assertEqual(result['schema']['unknown_units'], ['yaw'])
        self.assertEqual(result['schema']['missing_required_columns'], ['diagnostics'])
        self.assertFalse(result['provenance']['source_claim_verified'])
        result = self.audit('bag_ns,yaw\n1,0.1\n', units={'yaw':'rad'})
        self.assertEqual(result['schema']['declared_units_unverified'], {'yaw':'rad'})
        self.assertFalse(result['readiness']['accepted_for_rl_or_deployment'])

    def test_nonfinite_numeric_content(self):
        result = self.audit('bag_ns,x\n1,nan\n2,inf\n3,\n4,abc\n5,1.5\n')
        self.assertEqual(result['numeric_content_counts']['x'], {'finite':1,'nonfinite':2,'nonnumeric':1,'missing':1})

    def test_declared_unit_requires_numeric_content(self):
        result = self.audit("bag_ns,yaw\n1,abc\n2,0\n", units={"yaw":"rad"})
        self.assertIn("nonnumeric_declared_unit_column", [v["code"] for v in result["violations"]])

    def test_blank_records_are_missing_and_not_bridged(self):
        result = self.audit("bag_ns\n1\n\n2\n")
        self.assertEqual(result["rows"], 3)
        self.assertEqual(result["timestamps"]["bag_ns"]["missing"], 1)
        self.assertEqual(result["timestamps"]["bag_ns"]["positive_adjacent_delta_count"], 0)

    def test_empty_file(self):
        result = self.audit('')
        self.assertEqual(result['rows'], 0)
        self.assertIn('empty_stream', [v['code'] for v in result['violations']])

    def test_cli_requires_basis(self):
        result = subprocess.run([sys.executable,str(SCRIPT),'missing.csv'], capture_output=True,text=True)
        self.assertEqual(result.returncode,2)
        self.assertIn('--time-basis', result.stderr)

    def test_cli_error_and_independent_streams(self):
        with tempfile.TemporaryDirectory() as directory:
            good = Path(directory)/'good.csv'
            good.write_text('bag_ns\n1\n2\n')
            result = subprocess.run([sys.executable,str(SCRIPT),'--time-basis','bag_ns',str(good),str(good)+'-missing'],capture_output=True,text=True)
            self.assertEqual(result.returncode,2)
            streams = json.loads(result.stdout)['streams']
            self.assertEqual(streams[0]['rows'],2)
            self.assertEqual(streams[1]['violations'][0]['code'],'input_error')
            self.assertFalse(streams[0]['readiness']['accepted_for_rl_or_deployment'])

    def test_cli_zero_is_integrity_only(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'good.csv'
            path.write_text('bag_ns\n1\n2\n')
            result = subprocess.run([sys.executable,str(SCRIPT),'--time-basis','bag_ns',str(path)],capture_output=True,text=True)
            self.assertEqual(result.returncode,0)
            self.assertFalse(json.loads(result.stdout)['streams'][0]['readiness']['accepted_for_rl_or_deployment'])


if __name__ == '__main__':
    unittest.main()
