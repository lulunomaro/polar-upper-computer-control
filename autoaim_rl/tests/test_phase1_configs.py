"""Phase 1 acceptance: the 10 configs load, and they cannot drift from the code (goal §36).

The important test here is ``test_dr_config_matches_the_environment``: every randomisation range
lives in ``configs/domain_randomization.yaml`` *and* is checked against the training environment's
``DrCfg``.  A magic number that exists in only one of the two places fails the test, which is the
only way a config file stays honest over time.
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]           # .../autoaim_rl
REPO = ROOT.parent                                   # the polar-upper-computer-control clone
for path in (ROOT, ROOT / "isaac" / "autoaim", REPO / "sim2real"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from common.config import REQUIRED, load_all, load_config  # noqa: E402


def _dr_entries(dr: dict) -> dict[str, dict]:
    """Flatten the DR yaml into {field_name: {min, max}} for the wired sections only."""

    out: dict[str, dict] = {}
    for section, values in dr.items():
        if not isinstance(values, dict) or section in ("provenance_legend",):
            continue
        for key, spec in values.items():
            if isinstance(spec, dict) and "min" in spec and "max" in spec:
                out[key] = spec
    return out


class ConfigTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.all = load_all()

    def test_all_ten_configs_load_with_required_keys(self):
        self.assertEqual(set(self.all), set(REQUIRED))
        for name, data in self.all.items():
            self.assertIsInstance(data, dict, name)

    def test_min_max_pairs_are_ordered(self):
        for key, spec in _dr_entries(self.all["domain_randomization"]).items():
            self.assertLessEqual(float(spec["min"]), float(spec["max"]), key)

    def test_target_book_ranges_are_present(self):
        dr = self.all["domain_randomization"]
        self.assertEqual(float(dr["target"]["distance_m"]["min"]), 0.4)
        self.assertEqual(dr["target"]["distance_m"]["sampling"], "log_uniform")
        self.assertEqual(float(dr["target"]["spin_rad_s"]["min"]), -20.0)
        self.assertEqual(float(dr["target"]["spin_rad_s"]["max"]), 20.0)
        self.assertEqual(float(dr["target"]["linear_speed_mps"]["max"]), 5.0)

    def test_dr_config_matches_the_environment(self):
        """Every DrCfg field appears in the yaml, with the same range, and vice versa."""

        from autoaim_vec import DrCfg                            # noqa: PLC0415

        yaml_entries = _dr_entries(self.all["domain_randomization"])
        fields = {f.name: f.default for f in DrCfg.__dataclass_fields__.values()
                  if f.name != "enabled"}
        missing_in_yaml = sorted(set(fields) - set(yaml_entries))
        self.assertEqual(missing_in_yaml, [], f"DR fields missing from the yaml: {missing_in_yaml}")
        for name, default in fields.items():
            lo, hi = default
            self.assertAlmostEqual(float(yaml_entries[name]["min"]), float(lo), places=9, msg=name)
            self.assertAlmostEqual(float(yaml_entries[name]["max"]), float(hi), places=9, msg=name)

    def test_unwired_spec_axes_are_declared_not_hidden(self):
        spec_only = self.all["domain_randomization"]["spec_only_not_wired"]
        for key in ("depth_sigma_frac", "burst_dropout_frames", "outlier_p", "timestamp_jitter_s",
                    "dispersion_mrad", "pid_gain_frac", "mass_frac", "damping_frac", "backlash_rad"):
            self.assertIn(key, spec_only)
            self.assertIn("note", spec_only[key])

    def test_robot_pid_matches_the_real_firmware_config(self):
        """The PID numbers must be the ones the team tuned on the real gimbal (goal §7)."""

        import yaml

        sentry = REPO / "sentry-rmcs" / "ros2_ws" / "src" / "sentry_bringup" / "config" / "sentry.yaml"
        if not sentry.exists():
            self.skipTest(f"{sentry} not present in this checkout")
        real = yaml.safe_load(sentry.read_text(encoding="utf8")) or {}

        def find(obj, key):
            if isinstance(obj, dict):
                if key in obj:
                    return obj[key]
                for value in obj.values():
                    got = find(value, key)
                    if got is not None:
                        return got
            return None

        pairs = [("yaw_angle_kp", 18.0), ("yaw_angle_ki", 0.008), ("yaw_angle_kd", 0.18),
                 ("yaw_velocity_kp", 1.482), ("pitch_angle_kp", 20.0), ("pitch_angle_kd", 0.3),
                 ("pitch_velocity_kp", 0.23712)]
        gimbal = self.all["robot"]["gimbal"]
        ours = {"yaw_angle_kp": gimbal["yaw"]["angle_pid"]["kp"],
                "yaw_angle_ki": gimbal["yaw"]["angle_pid"]["ki"],
                "yaw_angle_kd": gimbal["yaw"]["angle_pid"]["kd"],
                "yaw_velocity_kp": gimbal["yaw"]["velocity_pid"]["kp"],
                "pitch_angle_kp": gimbal["pitch"]["angle_pid"]["kp"],
                "pitch_angle_kd": gimbal["pitch"]["angle_pid"]["kd"],
                "pitch_velocity_kp": gimbal["pitch"]["velocity_pid"]["kp"]}
        for key, expected in pairs:
            real_value = find(real, key)
            if real_value is None:
                continue
            self.assertAlmostEqual(float(real_value), float(expected), places=9, msg=key)
            self.assertAlmostEqual(float(ours[key]), float(expected), places=9, msg=key)

    def test_the_reward_weights_come_from_the_yaml(self):
        """``reward.yaml`` was the one config nothing read (measured 2026-09-25).

        The twin duplicated every weight as a ``ChainVecCfg`` default, so the document and the code
        agreed only by luck -- the same state that produced the safety-layer and field-tuning drift, and
        the worst place for it, because these numbers decide what the policy optimises.  They are wired
        now; this checks both ends: the effective values equal the document, and a stripped tree (no
        ``configs/``) still builds on the fallback.
        """

        import inspect

        from gimbal_lab.envs import chain_vec_env
        from gimbal_lab.envs.chain_vec_env import ChainVecCfg, reward_defaults

        reward = self.all["reward"]
        config = ChainVecCfg()
        pairs = (("hit_reward", "hit_reward"), ("center_hit_reward", "center_hit_reward"),
                 ("valid_fire_reward", "valid_fire_reward"), ("miss_penalty", "miss_penalty"),
                 ("ammo_penalty", "ammo_penalty"), ("saturation_penalty", "saturation_penalty"),
                 ("joint_limit_penalty", "joint_limit_penalty"),
                 ("excessive_jerk_penalty", "jerk_penalty"),
                 ("impact_point_distance_reward", "impact_shaping"),
                 ("reward_scale", "reward_scale"),
                 ("fire_when_misaligned_penalty", "fire_when_misaligned_penalty"),
                 ("misaligned_fire_threshold_deg", "misaligned_fire_threshold_deg"))
        for yaml_key, field in pairs:
            self.assertAlmostEqual(float(getattr(config, field)), float(reward[yaml_key]), places=12,
                                   msg=f"{yaml_key} -> {field}")
        # V1 scores the hit instead of damage: the yaml says so and the environment has no such field
        self.assertEqual(float(reward["damage_reward"]), 0.0)
        self.assertFalse(hasattr(config, "damage_reward"))
        # the fallback carries the same numbers, so a container without configs/ behaves identically
        self.assertEqual(reward_defaults({}), reward_defaults(reward))
        # and the wiring lives in the module, not in a comment
        self.assertIn('load_config("reward")', inspect.getsource(chain_vec_env.reward_defaults))

    def test_deployment_limits_match_the_field_tuning_module(self):
        sys.path.insert(0, str(ROOT / "sim2real"))
        from autoaim_tuning import LIMITS

        tune = self.all["deployment"]["field_tuning"]["defaults"]
        self.assertAlmostEqual(tune["fire_angle_tol_deg"],
                               self.all["deployment"]["safety"]["fire_permission"]
                               ["max_aim_error_deg"], places=9)
        self.assertAlmostEqual(tune["fire_cooldown_s"],
                               self.all["deployment"]["safety"]["fire_permission"]["cooldown_s"],
                               places=9)
        for key, value in tune.items():
            lo, hi = LIMITS[key]
            self.assertLessEqual(lo, float(value), key)
            self.assertLessEqual(float(value), hi, key)

    def test_curriculum_and_evaluation_cover_the_target_book(self):
        cur = self.all["curriculum"]
        self.assertEqual(set(cur["dr_stages"]), {f"DR{i}" for i in range(8)})
        self.assertEqual(set(cur["target_stages"]), {f"stage{i}" for i in range(10)})
        names = [s["name"] for s in self.all["evaluation"]["scenarios"]]
        for required in ("static", "translation", "spin_20", "pnp_dropout", "high_latency",
                         "low_bullet_speed", "high_inertia"):
            self.assertIn(required, names)
        ood = self.all["evaluation"]["ood_grid"]
        self.assertEqual(ood["omega_rad_s"], [22, 25, 30])
        self.assertEqual(ood["delay_ms"], [90, 120])

    def test_unknown_config_name_is_rejected(self):
        with self.assertRaises(KeyError):
            load_config("no_such_config")


if __name__ == "__main__":
    unittest.main()
