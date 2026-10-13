import _paths
from _paths import HERE
from dataclasses import replace
import copy,json,math,unittest
import numpy as np
from dynamic_revision.motion import motion_spec,sample_at_ns,plate_states,STEP_NS

PLAN=HERE.parent/'autoaim-dynamic-benchmark-stage1/registration/DYNAMIC_STAGE1_PLAN.json'
CASES=json.loads(PLAN.read_text())['cases']

class AnalyticMotionTests(unittest.TestCase):
    def test_six_registered_recipes_consumed_without_changes(self):
        for case in CASES:
            spec=motion_spec(case); tr=case['trajectory']
            self.assertEqual(spec.omega_mean_rad_s,tr['rotation_rate_bias_rad_s'])
            self.assertEqual(spec.omega_amplitude_rad_s,tr['rotation_rate_amplitude_rad_s'])
            self.assertEqual(spec.rotation_frequency_hz,tr['rotation_frequency_hz'])
            self.assertEqual(spec.height_phase_rad,tr['vertical_phase_rad'])
            self.assertEqual(spec.plate_height_offsets_m,tuple(tr['plate_height_offsets_m']))
            self.assertEqual(sample_at_ns(spec,0)['theta_rad'],case['initial_target_yaw_rad'])

    def test_exact_nanosecond_input(self):
        spec=motion_spec(CASES[0])
        for bad in (0.,True,'0',None,np.int64(0)):
            with self.assertRaises(TypeError):sample_at_ns(spec,bad)
        self.assertEqual(sample_at_ns(spec,-1)['time_ns'],-1)

    def test_derivatives_and_plate_velocity_forward_backward(self):
        # Centered finite differences combine O(h^2) truncation with binary64
        # cancellation at up to t=27s; conservative absolute tolerances are
        # 2e-8 rad/s or m/s, far below the geometric contract tolerances.
        h_ns=10000;h=h_ns/1e9
        for case in CASES:
            spec=motion_spec(case)
            for ns in range(-1000000000,27000000001,137000000):
                a=sample_at_ns(spec,ns-h_ns);b=sample_at_ns(spec,ns+h_ns);c=sample_at_ns(spec,ns)
                self.assertAlmostEqual((b['theta_rad']-a['theta_rad'])/(2*h),c['omega_rad_s'],delta=2e-8)
                self.assertAlmostEqual((b['omega_rad_s']-a['omega_rad_s'])/(2*h),c['alpha_rad_s2'],delta=2e-8)
                self.assertAlmostEqual((b['center_lift_m']-a['center_lift_m'])/(2*h),c['center_vz_m_s'],delta=2e-10)
                self.assertAlmostEqual((b['center_vz_m_s']-a['center_vz_m_s'])/(2*h),c['center_az_m_s2'],delta=3e-10)
                for p0,p1,pc in zip(plate_states(spec,ns-h_ns),plate_states(spec,ns+h_ns),plate_states(spec,ns)):
                    np.testing.assert_allclose((p1['center_world_m']-p0['center_world_m'])/(2*h),pc['center_velocity_world_m_s'],atol=2e-8,rtol=0)

    def test_independent_simpson_integration(self):
        # Direct numeric integral of the declared rate, rather than a second
        # copy of the angle antiderivative.
        for case in CASES:
            spec=motion_spec(case)
            for end_ns in (500000000,2800000000,25010000000,-3000000000):
                n=10000;t=np.linspace(0,end_ns/1e9,n+1)
                rate=spec.omega_mean_rad_s+spec.omega_amplitude_rad_s*np.sin(2*np.pi*spec.rotation_frequency_hz*t+spec.rotation_phase_rad)
                integral=(t[-1]-t[0])/(3*n)*(rate[0]+rate[-1]+4*rate[1:-1:2].sum()+2*rate[2:-1:2].sum())
                self.assertAlmostEqual(sample_at_ns(spec,end_ns)['theta_rad']-spec.theta0_rad,integral,delta=1e-8)

    def test_period_phase_zero_crossing_and_wrap_continuity(self):
        spec=motion_spec(CASES[2]);freq=spec.rotation_frequency_hz;k=2*math.pi*freq
        # Integer-ns quantization residual is bounded, not assumed exact.
        period_ns=round(1e9/freq)
        for ns in (0,1000000000,20000000000):
            a=sample_at_ns(spec,ns);b=sample_at_ns(spec,ns+period_ns)
            self.assertAlmostEqual(a['omega_rad_s'],b['omega_rad_s'],delta=5e-9)
            self.assertAlmostEqual(a['theta_rad'],b['theta_rad'],delta=5e-9)
        for n in range(2,19):
            zero_ns=round((n*math.pi-spec.rotation_phase_rad)/k*1e9)
            a=sample_at_ns(spec,zero_ns-1000);b=sample_at_ns(spec,zero_ns+1000)
            self.assertLess(a['omega_rad_s']*b['omega_rad_s'],0)
            self.assertLess(abs(a['theta_rad']-b['theta_rad']),1e-10)
        const=motion_spec(CASES[0]);wrap_ns=round((2*math.pi-const.theta0_rad)/const.omega_mean_rad_s*1e9)
        a,b=[plate_states(const,wrap_ns+i) for i in (-1,1)]
        self.assertGreater(sample_at_ns(const,wrap_ns+1)['theta_rad'],2*math.pi)
        for p,q in zip(a,b):
            self.assertLess(np.max(np.abs(p['center_world_m']-q['center_world_m'])),5e-9)

    def test_positive_and_reversing_ranges(self):
        for index,bounds in ((0,(2*math.pi,2*math.pi)),(1,(math.pi,3*math.pi)),(2,(-3*math.pi,3*math.pi))):
            spec=motion_spec(CASES[index]);values=[sample_at_ns(spec,n)['omega_rad_s'] for n in range(0,25010000000,5000000)]
            self.assertGreaterEqual(min(values),bounds[0]-1e-12)
            self.assertLessEqual(max(values),bounds[1]+1e-12)
            if index==2:self.assertLess(min(values),0);self.assertGreater(max(values),0)

    def test_zero_amplitude_equivalence_inside_new_protocol(self):
        base=motion_spec(CASES[0]); other=replace(motion_spec(CASES[5]),omega_mean_rad_s=base.omega_mean_rad_s,omega_amplitude_rad_s=0.,height_amplitude_m=0.,plate_height_offsets_m=(0.,)*4)
        for ns in range(0,25010000001,130000000):
            self.assertEqual(sample_at_ns(base,ns),sample_at_ns(other,ns))
            for a,b in zip(plate_states(base,ns),plate_states(other,ns)):
                np.testing.assert_array_equal(a['center_world_m'],b['center_world_m'])
                np.testing.assert_array_equal(a['center_velocity_world_m_s'],b['center_velocity_world_m_s'])

    def test_bad_frequency_or_conflicting_phase_fails_closed(self):
        c=copy.deepcopy(CASES[1]);c['trajectory']['rotation_frequency_hz']=0.
        with self.assertRaises(ValueError):motion_spec(c)
        c=copy.deepcopy(CASES[1]);c['dynamic_phase_rad']+=.1
        with self.assertRaises(ValueError):motion_spec(c)

if __name__=='__main__':unittest.main()
