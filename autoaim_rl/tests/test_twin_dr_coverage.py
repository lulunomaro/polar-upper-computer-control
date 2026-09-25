"""Every DR axis in `configs/domain_randomization.yaml` is classified *for the twin line*.

The yaml is the shared DR contract, and its header notes that the yaml<->code identity check
(`tests/test_phase1_configs.py`) covers the **Isaac** line's `DrCfg`.  The twin line -- the one that
produced the delivered checkpoint -- has its own, smaller world, and nothing forced anyone to notice when an
axis was added to the yaml and left out of the twin.  That is exactly what happened to the measured PnP
dropout band: the config said `measured: 0.0-0.179` on 2026-09-24 and the twin trainer kept training at a
fixed 2 % for two days, worth 16.6 % of hits per episode.

So each yaml axis carries one of four verdicts for the twin:

* ``wired``    -- the trainer can set it (a flag exists), so the training world covers it;
* ``cfg-only`` -- the twin models it, but no entry point exposes it (scoring rows can still pass it);
* ``fixed``    -- the twin carries a fixed value for it (usually from `configs/robot.yaml` or a literal);
* ``absent``   -- the twin has no counterpart; the note says what it does instead.

The tests keep the table honest (the axes match the yaml, the named fields and flags exist) and stop a new
yaml axis from being silently ignored.  Print the table with
``python tests/test_twin_dr_coverage.py``.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg      # noqa: E402

YAML = ROOT / "configs" / "domain_randomization.yaml"
TRAINER = ROOT / "scripts" / "train_recurrent_ppo.py"

# axis (section.key): (verdict, twin cfg fields, trainer flags, note)
COVERAGE: dict[str, tuple[str, tuple[str, ...], tuple[str, ...], str]] = {
    "twin_closed_loop.damping_ratio": ("wired", ("damping_ratio_range",), ("--damping_ratio",), ""),
    "perception.latency_s": ("cfg-only", ("min_latency_s", "max_latency_s"), (),
                             "scenario rows set it; the twin default 0.005-0.12 is wider than the measured "
                             "0.040-0.12, i.e. it also trains the easier case"),
    "perception.update_hz": ("cfg-only", ("camera_hz_range",), (),
                             "the cfg default repeats the same 24-45 Hz band"),
    "perception.pos_sigma_m": ("absent", (), (),
                               "PnP noise enters as pixels (lateral) plus a depth fraction; there is no "
                               "metre-valued position noise knob"),
    "perception.angle_sigma_rad": ("cfg-only", ("yaw_sigma_deg",), (),
                                   "the twin's band is 2-5 deg = 0.035-0.087 rad, 3-10x the measured "
                                   "0.002-0.020 rad -- more noise than reality, not less"),
    "perception.glitch_p": ("cfg-only", ("dropout_p", "burst_frames"), (),
                            "single-frame glitches fold into the dropout/burst model"),
    "perception.loss_per_s": ("cfg-only", ("outage_period_s",), (),
                              "different parametrisation: a periodic outage length/period, not a loss "
                              "process with a rate"),
    "perception.loss_dur_s": ("cfg-only", ("outage_len_s",), (), "as above, the outage length"),
    "perception.false_per_s": ("wired", ("spurious_rate_per_s", "spurious_rate_max"),
                               ("--spurious_rate_per_s", "--spurious_rate_max"),
                               "band semantics like the dropout axis: the real logs read 11.27/min while "
                               "operating and 49.1/min conditional on being locked, so the recipe sets the "
                               "band [0.188, 0.818] /s"),
    "perception.false_angle_rad": ("cfg-only",
                                   ("spurious_amp_median_deg", "spurious_amp_sigma_deg",
                                    "spurious_tail_p"), (), ""),
    "perception.false_dur_s": ("cfg-only", ("spurious_dur_median_s", "spurious_dur_sigma"), (), ""),
    "perception.reacq_confirm_s": ("absent", (), (),
                                   "no re-acquisition confirm delay; the tracker seeds on the first fresh "
                                   "frame"),
    "perception.hold_last_s": ("absent", (), (),
                               "the twin coasts on the last aim direction with no configurable hold window"),
    "perception.far_dropout_p": ("wired", ("dropout_p", "dropout_p_max"), ("--dropout_p_max",), ""),
    "perception.blur_dropout_p": ("wired", ("dropout_p", "dropout_p_max"), ("--dropout_p_max",),
                                  "the twin has one dropout channel, so blur and far share the flag"),
    "camera.fov_h_deg": ("absent", (), (),
                         "visibility is FACING_COS_THRESHOLD + MAX_PLATE_RANGE_M; no field of view"),
    "camera.image_px": ("absent", (), (),
                        "the focal length is the literal 1229 px inside the lateral-noise formula"),
    "camera.pixel_sigma_px": ("cfg-only", ("lateral_sigma_px",), (),
                              "the cfg default repeats the same 0.4-1.5 px band"),
    "camera.frame_margin_px": ("absent", (), (), "no pixel margin in the visibility test"),
    "dynamics.bandwidth_hz": ("cfg-only", ("bandwidth_hz_range",), (),
                              "default 0.6-4.0 Hz stays wider than the measured 0.8-1.9 on purpose "
                              "(documented at the field) and no entry point can pass the measured band; "
                              "measured cost on the delivered rows is inside seed noise "
                              "(scripts/probe_bandwidth_band.py)"),
    "dynamics.pitch_bandwidth_hz": ("absent", (), (), "one bandwidth drives both axes"),
    "dynamics.yaw_rate_max": ("fixed", (), (), "hard-coded (1.6, 3.0) in reset() = the measured band"),
    "dynamics.pitch_rate_max": ("fixed", (), (), "the same rate ceiling drives both axes"),
    "dynamics.yaw_acc_max": ("fixed", (), (), "hard-coded (60, 200) in reset() = the measured band"),
    "dynamics.pitch_acc_max": ("fixed", (), (),
                               "the same acceleration ceiling drives both axes (the yaml's pitch band is "
                               "narrower)"),
    "dynamics.j_yaw": ("fixed", (), (),
                       "read from configs/robot.yaml and scaled by mass_frac under --dr_extra; the torque "
                       "chain itself is the Isaac line's"),
    "dynamics.j_pitch": ("fixed", (), (), "as above"),
    "dynamics.vel_bandwidth_hz": ("cfg-only", ("rate_bandwidth_hz",), (),
                                  "the twin's inner rate loop (only active in the second-order branch); "
                                  "its band is 2-12 Hz against the yaml's 3-15"),
    "dynamics.vel_integral_s": ("absent", (), (), "the twin's inner loop is first order; no integrator"),
    "dynamics.vel_int_limit": ("absent", (), (), "as above"),
    "dynamics.torque_max_yaw": ("fixed", (), (),
                                "configs/robot.yaml's torque limit; the twin clamps rate and acceleration, "
                                "not torque"),
    "dynamics.torque_max_pitch": ("fixed", (), (), "as above"),
    "dynamics.torque_slew_yaw": ("absent", (), (), "no torque-slew model (rate/acceleration ceilings)"),
    "dynamics.torque_slew_pitch": ("absent", (), (), "as above"),
    "dynamics.friction_yaw": ("fixed", (), (),
                              "configs/robot.yaml; --dr_extra adds a viscous damping scale"),
    "dynamics.friction_pitch": ("fixed", (), (), "as above"),
    "dynamics.stiction_yaw": ("fixed", (), (), "configs/robot.yaml"),
    "dynamics.stiction_pitch": ("fixed", (), (), "configs/robot.yaml"),
    "dynamics.gravity_torque_pitch": ("fixed", (), (),
                                      "configs/robot.yaml, scaled by mass_frac under --dr_extra"),
    "dynamics.gain_err": ("wired", (), ("--dr_extra",),
                          "dr_extra's pid_gain_scale is the closed-loop equivalent (+-20% against the "
                          "yaml's 0.85-1.15)"),
    "dynamics.yaw_bias_rad": ("fixed", (), (),
                              "configs/robot.yaml's zero bias; the twin adds a fixed measurement bias "
                              "rather than a DR band"),
    "dynamics.pitch_bias_rad": ("fixed", (), (), "as above"),
    "dynamics.cross_talk": ("absent", (), (), "no axis cross-talk"),
    "dynamics.feedback_quant_rad": ("absent", (), (), "the twin's feedback is exact"),
    "command_path.control_hz": ("wired", ("command_period_s",), ("--command_period_s",), ""),
    "command_path.cmd_latency_s": ("wired", ("cmd_latency_s",), ("--cmd_latency_s",), ""),
    "command_path.cmd_dropout_s": ("absent", (), (),
                                   "no command dropout; the twin models measurement dropout instead"),
    "command_path.cmd_scale_err": ("absent", (), (),
                                   "no command-scale error; the plant gain is scaled instead "
                                   "(pid_gain_scale)"),
    "extrinsics.muzzle_offset_m": ("fixed", (), (),
                                   "read from configs/robot.yaml's gimbal->muzzle geometry; --dr_extra "
                                   "adds a +-5 mm mount error, which is a different quantity"),
    "extrinsics.boresight_yaw_rad": ("wired", (), ("--dr_extra",),
                                     "dr_extra's bore tilt (+-0.2 deg) is the alignment error"),
    "extrinsics.boresight_pitch_rad": ("wired", (), ("--dr_extra",), "as above"),
    "extrinsics.boresight_roll_rad": ("absent", (), (), "the bore tilt is one angle, not a per-axis roll"),
    "target.distance_m": ("wired", ("distance_m", "near_frac", "far_frac"),
                          ("--near_frac", "--far_frac"), ""),
    "target.ring_radius_scale": ("cfg-only", ("ring_radius_frac_range",), (),
                                 "the cfg default repeats the same 0.92-1.08 band"),
    "target.radius_forward_scale": ("absent", (), (), "one ring radius, not forward/lateral scales"),
    "target.radius_lateral_scale": ("absent", (), (), "as above"),
    "target.height_lateral_m": ("absent", (), (), "no lateral plate offset"),
    "target.armor_w_scale": ("absent", (), (), "plate size is fixed (ring_radius_m / plate_height_m)"),
    "target.armor_h_scale": ("absent", (), (), "as above"),
    "target.armor_tilt_rad": ("absent", (), (), "no plate tilt"),
    "target.spin_rad_s": ("wired", ("spin_rad_s",), ("--spin_max",), ""),
    "target.linear_speed_mps": ("cfg-only", ("target_speed_mps",), (),
                                "the band is only reachable from cfg; --target_motion picks the mode"),
    "estimator.est_centre_sigma_m": ("absent", (), (),
                                     "estimator-error axes belong to the Isaac line's noisy estimator; the "
                                     "twin's tracker consumes the same measurements the bridge does"),
    "estimator.est_omega_sigma_rad_s": ("absent", (), (), "as above"),
    "estimator.est_angle_sigma_rad": ("absent", (), (), "as above"),
    "estimator.est_radius_sigma_frac": ("absent", (), (), "as above"),
    "estimator.est_settle_s": ("absent", (), (), "as above"),
    "estimator.est_settle_mult": ("absent", (), (), "as above"),
    "shooter.bullet_speed_nominal": ("cfg-only", ("bullet_speed_mps",), (),
                                     "cfg field only; scenario rows and eval flags set it"),
    "shooter.bullet_speed_spread": ("cfg-only", ("bullet_speed_spread",), (), ""),
    "shooter.fire_delay_s": ("cfg-only", ("fire_delay_s",), (), ""),
    "shooter.drag_coeff": ("absent", (), (),
                           "the twin's reward projectile integrates without drag; the solver's reference "
                           "is the drag-free closed form"),
    "shooter.gravity_scale": ("absent", (), (), "gravity is the literal 9.81"),
    "shooter.ttl_scale": ("absent", (), (), "the projectile time-to-live is the literal 3 s"),
    "feedback.feedback_scale_err": ("absent", (), (), "the twin's feedback is exact"),
    "feedback.feedback_dropout_s": ("absent", (), (), "no feedback dropout"),
    "spec_only_not_wired.depth_sigma_frac": ("cfg-only", ("depth_sigma_frac",), (),
                                             "the yaml section says it is not wired into the Isaac DR; "
                                             "the twin does read it"),
    "spec_only_not_wired.burst_dropout_frames": ("cfg-only", ("burst_frames",), (), ""),
    "spec_only_not_wired.outlier_p": ("wired", (), ("--dr_extra",),
                                      "dr_extra's 2 % gross outliers; the rate itself is a literal"),
    "spec_only_not_wired.timestamp_jitter_s": ("absent", (), (), "no timestamp jitter in the latency model"),
    "spec_only_not_wired.dispersion_mrad": ("wired", (), ("--dr_extra",), "0-3 mrad muzzle dispersion"),
    "spec_only_not_wired.pid_gain_frac": ("wired", (), ("--dr_extra",), "pid_gain_scale 0.8-1.2"),
    "spec_only_not_wired.mass_frac": ("wired", (), ("--dr_extra",), "mass_frac 0.7-1.3"),
    "spec_only_not_wired.damping_frac": ("wired", (), ("--dr_extra",), "damping_scale 0.4-2.0"),
    "spec_only_not_wired.backlash_rad": ("wired", (), ("--dr_extra",), "backlash 0-2 mrad"),
}


def yaml_axes() -> set:
    doc = yaml.safe_load(YAML.read_text(encoding="utf8"))
    axes = set()
    for section, block in doc.items():
        if not isinstance(block, dict):
            continue
        for key, value in block.items():
            if isinstance(value, dict) and ("min" in value or "max" in value):
                axes.add(f"{section}.{key}")
    return axes


def trainer_flags() -> set:
    return set(re.findall(r'ap\.add_argument\("(--[a-zA-Z_]+)"',
                          TRAINER.read_text(encoding="utf8")))


def markdown_table() -> str:
    lines = ["| yaml 轴 | twin 判定 | cfg 字段 | 训练开关 | 说明 |",
             "|---|---|---|---|---|"]
    for axis in sorted(COVERAGE):
        verdict, fields, flags, note = COVERAGE[axis]
        lines.append(f"| `{axis}` | {verdict} | {', '.join('`' + f + '`' for f in fields) or '—'} | "
                     f"{', '.join('`' + f + '`' for f in flags) or '—'} | {note} |")
    return "\n".join(lines)


def test_every_yaml_axis_is_classified_for_the_twin():
    declared = set(COVERAGE)
    measured = yaml_axes()
    assert declared == measured, {
        "missing from the table": sorted(measured - declared),
        "stale in the table": sorted(declared - measured),
    }


def test_the_table_names_real_twin_fields():
    known = set(ChainVecCfg.__dataclass_fields__)
    for axis, (_verdict, fields, _flags, _note) in COVERAGE.items():
        for field in fields:
            assert field in known, (axis, field)


def test_the_table_names_real_trainer_flags():
    known = trainer_flags()
    for axis, (_verdict, _fields, flags, _note) in COVERAGE.items():
        for flag in flags:
            assert flag in known, (axis, flag)


def test_the_verdicts_match_their_evidence():
    for axis, (verdict, fields, flags, note) in COVERAGE.items():
        assert verdict in ("wired", "cfg-only", "fixed", "absent"), (axis, verdict)
        if verdict == "wired":
            assert flags, f"{axis}: 'wired' means a trainer flag can set it"
        if verdict == "cfg-only":
            assert fields and not flags, f"{axis}: 'cfg-only' means fields but no flag"
        if verdict in ("fixed", "absent"):
            assert note, f"{axis}: '{verdict}' has to say what the twin does instead"
            assert not flags, f"{axis}: '{verdict}' cannot also be settable"


def test_the_twin_world_covers_the_axes_with_measured_cost():
    """The two axes whose measured gap already bit this workstream must stay 'wired'."""

    assert COVERAGE["perception.far_dropout_p"][0] == "wired"
    assert COVERAGE["perception.blur_dropout_p"][0] == "wired"
    wired = [axis for axis, entry in COVERAGE.items() if entry[0] == "wired"]
    assert len(wired) >= 10, wired


if __name__ == "__main__":
    print(markdown_table())
