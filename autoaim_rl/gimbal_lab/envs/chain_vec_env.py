"""Vectorised torch twin of the gimbal chain -- the RL training environment (goal §9–§14/§16).

Same interfaces as the numpy reference, one implementation per concept, with equivalence pinned by
tests (``tests/test_phase8_chain_vec_env.py``):

* gimbal: the PID cascade of ``control/pid.py`` (position -> velocity -> torque) against a plant
  with inertia, friction/stiction, gravity, torque and rate limits;
* sensor: the virtual PnP of ``perception/virtual_pnp.py`` -- distance-scaled depth noise, pixel
  noise, per-run bias, a *real* latency buffer, dropout/burst/outlier;
* observation: the 21-D layout of ``common/observations/builder.py``;
* action: ``[dx, dy, dz, fire]`` -- the hit-point correction added to the analytic prediction, and
  the trigger (goal §4).  RL never emits torque/current.

The projectile used for the reward is the training-side integrator (semi-implicit Euler); the
*evaluation* uses ``evaluation/projectile.py`` (RK4), as goal §15 requires.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import torch

from common.config import load_config
from common.estimators import BatchedIdPhaseEstimator
from common.measurement_model import FACING_COS_THRESHOLD, MAX_PLATE_RANGE_M


def ballistic_reference(rho, dz, bullet_speed, gravity: float = 9.81):
    """Low-angle closed form for the elevation, the same numbers ``ballistic/solver.py`` returns.

    Drag is zero in every construction of ``BallisticSolver`` (``configs/ballistic.yaml`` keeps the
    coefficient at 0.0 for V1 and ``polish`` is off), and in that case the solver's own docstring says the
    closed form is exact -- so the training reference computed here has to equal the deployment one.  It was
    inline in ``step`` until 2026-09-26, which made that equality an eyeball check; a divergence (drag
    switched on, or ``polish=True``) would train the actor against one reference and fly the robot with
    another.  ``tests/test_reference_parity.py`` pins it.
    """

    k = 0.5 * gravity * rho ** 2 / bullet_speed ** 2
    disc = rho ** 2 - 4.0 * k * (dz + k)
    reachable = disc >= 0.0
    u = (rho - torch.sqrt(disc.clamp_min(0.0))) / (2.0 * k.clamp_min(1e-9))
    return torch.where(reachable, torch.arctan(u), torch.zeros_like(u)), reachable


def reward_defaults(config: dict | None = None) -> dict:
    """The reward weights from ``configs/reward.yaml`` (goal 14/36: one home per number).

    Measured 2026-09-25: nothing read ``reward.yaml`` -- the twin duplicated every weight as a dataclass
    default and the two happened to agree field for field, which is exactly the state that produced the
    safety-layer and field-tuning drift ("editing the yaml changed nothing").  The weights are the one
    set of numbers where that matters most, because they decide what the policy optimises.

    The literals below are the fallback for a stripped tree (the deployment container has no
    ``configs/``); ``excessive_jerk_penalty`` maps to ``jerk_penalty`` because the yaml kept the
    descriptive name and the field kept the short one.  ``damage_reward`` has no field: V1 scores a hit
    instead, as the yaml says.
    """

    fallback = {"reward_scale": 0.05, "hit_reward": 10.0, "center_hit_reward": 2.0,
                "miss_penalty": -3.0, "ammo_penalty": -0.05, "saturation_penalty": -0.1,
                "joint_limit_penalty": -10.0, "jerk_penalty": -0.02, "impact_shaping": 0.05,
                "fire_when_misaligned_penalty": -0.5, "valid_fire_reward": 0.2,
                "misaligned_fire_threshold_deg": 3.0}
    mapping = {"excessive_jerk_penalty": "jerk_penalty",
               "impact_point_distance_reward": "impact_shaping"}
    if config is None:
        try:
            config = load_config("reward")
        except Exception:                              # noqa: BLE001 - deployment must stay usable
            return fallback
    data = config
    out = dict(fallback)
    for yaml_key, value in data.items():
        field = mapping.get(yaml_key, yaml_key)
        if field in out and isinstance(value, (int, float)) and not isinstance(value, bool):
            out[field] = float(value)
    return out


REWARD = reward_defaults()

N_ARMOR = 4
# goal 9's translation modes, in one place so the config, the CLI and the step loop cannot drift apart
TARGET_MOTION_MODES: tuple[str, ...] = ("static", "cv", "constant_accel", "s_curve", "stop_and_go",
                                        "random_accel")
OBS_DIM = 21
PRIVILEGED_FIELDS = (
    "true_centre_x", "true_centre_y", "true_centre_z",
    "true_vel_x", "true_vel_y", "true_vel_z",
    "true_omega", "true_ring_radius", "true_plate_sin", "true_plate_cos",
    "true_yaw_rate", "true_pitch_rate", "actual_latency_s", "actual_fire_delay_s",
    "actual_bullet_speed", "inertia_scale", "friction_scale", "gravity_scale",
)
CRITIC_OBS_DIM = OBS_DIM + len(PRIVILEGED_FIELDS)


@dataclass
class ChainVecCfg:
    """Training ranges.  The measured DR ranges live in configs/domain_randomization.yaml; the
    subset wired here is listed in ``live_dr_axes`` so nothing pretends to be randomised when it
    is not."""

    control_hz: float = 100.0
    physics_substeps: int = 10
    episode_seconds: float = 3.0
    distance_m: tuple[float, float] = (0.4, 7.7)
    # Deliberate distance buckets (goal 23: the OOD gate currently loses 65-80% at point-blank and
    # beyond 8 m).  A log-uniform draw over 0.4-7.7 m puts only ~7.5% of the envs below 0.5 m, so the
    # near regime is nominally in range but effectively untrained; 8-12 m is not in the training
    # range at all.  A fraction of the envs is drawn from each bucket when these are >0.
    near_frac: float = 0.0
    far_frac: float = 0.0
    near_range_m: tuple[float, float] = (0.4, 1.2)
    far_range_m: tuple[float, float] = (7.7, 12.0)
    spin_rad_s: tuple[float, float] = (0.0, 20.0)
    spin_flip_per_s: float = 0.15
    ring_radius_m: float = 0.3205
    plate_height_m: float = 0.35
    max_latency_s: float = 0.12
    min_latency_s: float = 0.005
    max_measurement_age_s: float = 0.25      # must match ObservationBuilder's default
    depth_sigma_frac: tuple[float, float] = (0.05, 0.08)
    lateral_sigma_px: tuple[float, float] = (0.4, 1.5)
    yaw_sigma_deg: tuple[float, float] = (2.0, 5.0)
    dropout_p: float = 0.02
    burst_frames: tuple[int, int] = (1, 4)
    bullet_speed_mps: float = 25.0
    bullet_speed_spread: float = 0.02
    fire_delay_s: float = 0.01
    max_hit_correction_m: float = 0.5
    reward_scale: float = REWARD["reward_scale"]
    hit_reward: float = REWARD["hit_reward"]
    center_hit_reward: float = REWARD["center_hit_reward"]
    miss_penalty: float = REWARD["miss_penalty"]
    ammo_penalty: float = REWARD["ammo_penalty"]
    saturation_penalty: float = REWARD["saturation_penalty"]
    joint_limit_penalty: float = REWARD["joint_limit_penalty"]
    # "step" (default) charges the penalty on every control step whose reference is outside the joint
    # limits; "event" charges it once per crossing.  Measured 2026-09-23: at point-blank range the
    # ballistic reference for a 0.4-0.5 m target is outside the pitch limit, so the per-step form
    # charges ~76 steps x -0.5 = -38 per episode -- 8x the hit reward at that range, which teaches the
    # policy that the near regime is a trap (its point-blank hit rate is 0.10 and it fires 0.1 shots).
    # The penalty is meant to stop the *policy* driving the gimbal into its limits, not to punish an
    # unreachable target, so the event form is the one that matches goal 14's intent.
    joint_limit_mode: str = "step"
    # Extra DR axes that were configured in configs/domain_randomization.yaml but never wired into the
    # twin (goal 12).  Off by default so every existing experiment stays reproducible.
    #   pid_gain_scale : 0.8-1.2 on the closed-loop bandwidth and acceleration ceiling (the twin has
    #                    no explicit PID; these two are its gain-equivalent knobs)
    #   dispersion_mrad: muzzle angular dispersion per shot (goal 12 "dispersion")
    #   outlier_p      : probability that a frame's measurement is rotated ~30 deg (goal 10/12)
    dr_extra: bool = False
    # Goal 12/13 sensor DR: "dropout 0-10 %, burst 1-5 frames".  The configured *range* was never
    # wired -- the twin used the fixed `dropout_p` (2 %) scaled by dr_scale, so a policy never met
    # more than 2 % in training while the acceptance table asks about 10 %.  Measured 2026-09-23 in
    # MuJoCo at 10 % frame loss: the learned trigger is unharmed (22 shots, hit rate 0.409 with the
    # correction forced to zero) but the learned correction costs -0.32 (0.091 with it), i.e. the
    # correction was never trained in the regime the row tests.  When `dropout_p_max > dropout_p`
    # every environment draws its own rate from [dropout_p, dropout_p_max] at reset (scaled by
    # dr_scale, exactly like the other axes), so one run covers the whole band.
    dropout_p_max: float = 0.0
    # Camera cadence.  The twin was written against a 24-45 Hz camera (goal §10 "frame jitter"); the
    # NUC's real profile runs 80 fps (`sentry-rmms/autaim/profiles/sentry_autoaim_cam.80fps.yaml`), so
    # the range is configurable and the default keeps every earlier experiment byte-identical.
    camera_hz_range: tuple[float, float] = (24.0, 45.0)
    # Deterministic measurement outages: the real 2026-09-23 logs show the target leaving the camera's
    # vertical field of view for ~0.9-1.0 s at a time (analysis/NEAR_FAST_20260923.md), which no dropout
    # model in this twin covered (its bursts are 1-5 *frames* = 33-167 ms).  With a period and a length
    # the measurement goes invalid for that window every period, exactly like a loss of sight line.
    outage_period_s: float = 0.0
    outage_len_s: float = 0.0
    # Measured spurious-target ("假目标") model, from the real 2026-09-22 logs
    # (`analysis/sim/s3_final_report.md` on origin/main, 11 segments / 915.7 s / 21013 diffs):
    #   * episodes arrive at 11.27/min while operating (Poisson), 82 % of them cost the lock within 1 s
    #   * amplitude: median 22.6 deg, p90 44.7, p99 170 -- a lognormal below 90 deg plus a 3.5 % tail
    #     above 90 deg (a complete flip of the plate association)
    #   * duration: median 130 ms, p90 438 ms -- i.e. several frames, not a single bad frame
    # The twin's own `dr_extra` outlier is a single frame rotated by a fixed 30 deg, so this axis is
    # both weaker in amplitude and much shorter than reality.
    spurious_rate_per_s: float = 0.0
    # Per-environment rate band, the same shape as the dropout band: with `spurious_rate_max` above
    # `spurious_rate_per_s` every environment draws its own spurious-target rate from
    # [spurious_rate_per_s, spurious_rate_max] at reset (scaled by `dr_scale`), so one run covers a measured
    # *interval* instead of a point.  The real logs give two readings -- 11.27/min while operating and
    # 49.1/min conditional on being locked (`evaluation/reports/REAL_FALSE_TARGETS_20260924.md`) -- and
    # `configs/domain_randomization.yaml` carries 0.2-1.5 /s for `perception.false_per_s`.  0.0 keeps the
    # historical single rate, and 0.0/0.0 keeps the axis off.
    spurious_rate_max: float = 0.0
    spurious_amp_median_deg: float = 22.6
    spurious_amp_sigma_deg: float = 0.363
    spurious_tail_p: float = 0.035
    spurious_dur_median_s: float = 0.13
    spurious_dur_sigma: float = 0.93
    # Closed-loop gimbal bandwidth.  The real yaw loop was identified from 21.8k samples of the 2026-09-22
    # live logs (`analysis/agent_D_control.md` on origin/main) at **1.0-1.9 Hz** (recommended 1.3 +- 0.5,
    # -45 deg at ~1.0 Hz, -90 deg at 1.6-2.5 Hz, gain 0.31 at 3.1 Hz) with an equivalent delay of
    # 0.06-0.09 s.  The twin's historical range (0.6-4.0 Hz) is wider on the top end than the real plant;
    # the default is kept so every earlier experiment reproduces, and callers pass the measured range
    # when scoring against reality.
    bandwidth_hz_range: tuple[float, float] = (0.6, 4.0)
    # Target-generator options from goal 9 that were missing from the twin:
    #   two_plate_frac : fraction of envs whose robot carries only 2 armor plates (the other two are
    #                    parked 100 m below the floor, so they are neither visible nor hittable)
    #   spin_accel_max : |angular acceleration| cap in rad/s^2 (0 = constant spin).  The ring's spin
    #                    then ramps during the episode (goal 9 "spin acceleration / deceleration").
    two_plate_frac: float = 0.0
    spin_accel_max: float = 0.0
    # Sinusoidal spin: omega(t) = spin_rad_s + spin_sine_amp_rad_s * sin(2*pi*f*t).  The goal's target
    # generator lists "variable spin" between constant spin and spin reversal; a sine is the natural
    # version of it, and with a large enough amplitude the ring genuinely reverses twice per period
    # (spin_dir keeps the per-environment mirror, so the product can change sign).  Default 0 keeps every
    # earlier experiment identical.
    spin_sine_amp_rad_s: float = 0.0
    spin_sine_hz: float = 0.0
    # Fraction of envs whose spin is drawn from the *slow* band (0-1 rad/s) regardless of the stage.
    # The curriculum's stage sets `spin_rad_s = (0, spin_max)`, so by the last stage only ~5% of envs
    # are below 1 rad/s and the policy forgets the stationary case: measured on v24_s7, the
    # stationary hit rate fell from 0.770 (its own base) to 0.576 during the run.  Keeping a floor of
    # slow envs is cheap insurance against that forgetting.
    static_frac: float = 0.0
    static_spin_max_rad_s: float = 1.0
    # Target *translation* (goal 9 stages 1-2: straight / lateral / diagonal / S curve / stop-and-go /
    # random acceleration).  The twin had none -- the ring only spun in place -- which also made
    # Baseline A ("constant velocity prediction") untestable.  Default "static" keeps every existing
    # experiment byte-identical.
    target_motion: str = "static"
    target_speed_mps: tuple[float, float] = (0.5, 5.0)
    # Half-width of the heading band around +-90 deg (purely lateral).  50 deg is the historical value;
    # 0 makes the translation purely lateral at the sampled speed, which is the only way to score the
    # same scenario as the independent engine's fixed (0, v, 0) target velocity.  Measured need: the
    # section 22 table compared twin rows at a *sampled* 0.5-5 m/s (mean 2.75) against MuJoCo rows at a
    # fixed 1.0-1.5 m/s, so "Translation" and "Spin + move" were 2-3x harder for the twin than the
    # numbers they were printed next to.
    target_heading_band_deg: float = 50.0
    target_box_m: tuple[float, float] = (4.0, 2.5)          # |lateral|, |depth drift|
    target_accel_mps2: tuple[float, float] = (0.5, 3.0)     # for target_motion="constant_accel"
    jerk_penalty: float = REWARD["jerk_penalty"]
    impact_shaping: float = REWARD["impact_shaping"]
    # Dense shaping on the *quality of the commanded aim* (goal 14: `impact_point_distance_reward`).
    # The old `impact_shaping` term only rewarded the gimbal for tracking whatever the head asked
    # for -- it said nothing about whether that ask was good, and measured rewards show the head
    # settling on a ~0.2 m offset that misses.  This term fires every step: battery of the commanded
    # trajectory against the plate plane, distance to the nearest plate centre, 1 at the centre and
    # 0 beyond `aim_quality_tol_m`.  Keep it small: hit reward must stay dominant (goal 14).
    aim_quality_weight: float = 0.0
    aim_quality_tol_m: float = 0.15
    # -w * |delta|^2.  With w=0 the head can hand out 0.5 m corrections for free, which is what the
    # v2-v10 checkpoints do; this prices the correction so it has to pay for itself.
    correction_penalty: float = 0.0
    # Extra price on the correction while the target is *not* spinning (`static_spin_max_rad_s`).
    # Measured pathology (evaluation/reports/STATIC_GATE_20260924.md): the head's correction costs
    # 0.75-2.2 hits per episode on a stationary target while earning its keep above ~2 rad/s, and both
    # training-side levers tried so far (`--static_frac`, v39 and v50) made the whole policy worse.  A
    # regime-specific price attacks the pathology directly: keep the correction free where it pays and
    # make the policy pay for it where it does not.
    static_correction_penalty: float = 0.0
    fire_when_misaligned_penalty: float = REWARD["fire_when_misaligned_penalty"]
    valid_fire_reward: float = REWARD["valid_fire_reward"]   # configs/reward.yaml; wiring it makes "fire inside the
                                          # gate" a positive signal instead of only the negative
                                          # one, which is what conditions the trigger
    misaligned_fire_threshold_deg: float = REWARD["misaligned_fire_threshold_deg"]
    # The deployment chain already gates the trigger (fresh measurement + aim error inside a
    # tolerance + cooldown, see configs/deployment.yaml).  Training the trigger *outside* that gate
    # asked the head to choose among moments it will never be offered on the robot, and the learned
    # logit then sat on the wrong side of zero when the engine changed (measured: 0 shots in
    # MuJoCo with the same ONNX that fires ~15 shots/episode in the twin).  With the gate in the
    # environment, the head only decides *when inside the allowed window*.
    fire_gate_enabled: bool = True
    fire_gate_tol_deg: float = 3.0
    # The action is a *correction* on top of an analytic constant-velocity lead (goal §4: "future
    # hit point, or an equivalent future hit-point correction").  Absolute corrections made the
    # policy learn a near-constant 0.5 m offset -- the baselines beat it 0.87 to 0.31 on a static
    # target -- so the well-conditioned residual form is the one trained here.
    residual_on_analytic_lead: bool = True
    # Which analytic base the correction is added to: "none" (absolute), "cv" (2-point velocity
    # lead) or "ring" (Baseline B's centre+rotation model, the strongest classical baseline: 0.83 on
    # a static target and 0.45 at 10 rad/s).
    base_lead: str = "cv"
    ring_history: int = 4
    # The ring tracker's rate is a phase change per *camera frame*, not per control tick.  The first form
    # divided the phase moved over a whole frame by one 10 ms tick -- and re-blended the rate on every tick,
    # because `trk_t` advances every tick -- which inflated it by frame/tick = 3-4x at a 24-45 Hz camera.
    # Measured 2026-09-25 on a *static* target (true omega = 0): the twin read |omega| = 1.88 rad/s,
    # sigma = 3.11, while the MuJoCo harness's identical tracker (frame form) read 0.67 / 0.87 on the same
    # noise, and the ring lead was over-rotated by up to 1.2 rad at 9.6 m -- 0.3 m of aim error against a
    # 0.135 m plate.  That is the section 22 Static row's -0.311 gap.  False reproduces the old form so the
    # pre-fix artefacts stay reproducible (A/B and the numbers above: docs/RING_TRACK_RATE_20260925.md).
    ring_track_frame_dt: bool = True
    # Where the ring tracker's coast *starts*.  False (historical): at the tick the frame arrived, which
    # makes a delayed frame look current and lags the lead by exactly the vision latency -- with a 4-plate
    # ring that lag folds modulo 90 deg and produces the non-monotone hit-rate curve in
    # docs/LATENCY_CURVE_20260926.md (10 rad/s swings 0.36 between 5 and 120 ms).  True anchors the coast at
    # the *exposure* time, which the twin already knows (`meas_age`) and the robot gets from the message
    # timestamp, so the lead advances by (latency + flight) instead of (elapsed + flight).
    ring_track_capture_t: bool = False
    # Mirror `ballistic/solver.py`'s envelope (min_range_m=0.30, max_range_m=20, max_pitch_rad=1.20).
    # The twin's closed form only checks reachability, so it aims and fires inside 0.30 m where the robot's
    # solver refuses -- and the bridge now holds instead (measured 2026-09-26: 1.688 % of the training mix,
    # 5.371 % of the point-blank bucket and 7.891 % of the near bucket sit inside 0.30 m).  With this on the
    # twin holds the last in-envelope reference and blocks the trigger there, i.e. trains the world the robot
    # actually has.  False keeps the historical behaviour (the delivered arm's task).
    ballistic_envelope: bool = False
    # The deployment regime rule (`configs/deployment.yaml` -> `regime`; measured in
    # `evaluation/reports/STATIC_GATE_20260924.md`, the channel fix in `..._20260926.md`): while the
    # *estimated* ring rate stays below `static_gate_omega` for `static_gate_dwell_s`, the bridge drops the
    # learned correction and flies the analytic base alone (`deployment/pnp_bridge.py`).  Neither the twin's
    # training world nor its section 22 column modelled it, so the "Static" row was answering a question the
    # robot never asks (twin 0.543 against MuJoCo 0.854 in `evaluation/reports/sim2sim_acceptance.json`).
    # None (default) keeps every artefact trained before 2026-09-26 bit-identical.
    static_gate_omega: float | None = None
    static_gate_dwell_s: float = 0.0
    # "id" is the shipped channel: the estimator consumes the plate id, which is the one that does not fold
    # at spin.  "tracker" reads the twin's own coasting tracker rate, i.e. the analogue of the bridge's
    # `_lead_state["omega"]` fallback rather than a copy of its `RotationRateEstimator`.
    static_gate_estimator: str = "id"
    # Armour-ring radius as a fraction of the nominal.  This used to be a raw u(0.92, 1.08) inside
    # reset(), which meant DR0 (dr_scale = 0, "no randomisation") still randomised it -- the one axis
    # that ignored the curriculum.  As a declared range it collapses with everything else.
    ring_radius_frac_range: tuple[float, float] = (0.92, 1.08)
    # Plant-model DR.  The second-order variant exists because the sim2sim trigger collapse is a
    # plant-shape sensitivity, but switching it on at 50% with a 2-12 Hz inner loop was *too* harsh
    # and cost real performance: with it, the policy scored 0.06-0.19 where the first-order model
    # scored 0.32-0.47, and loosening the fire gate from 3 to 10 deg only recovered to 0.12-0.20 --
    # i.e. the *aim* degraded, not the trigger.  Keep it available and off by default until it is
    # calibrated against a measured axis response.
    second_order_fraction: float = 0.0
    rate_bandwidth_hz: tuple[float, float] = (2.0, 12.0)
    # Closed-loop *shape*, not just speed.  The first-order lag above cannot overshoot at any
    # bandwidth, yet the real two-loop PID against the rigid plant overshoots 25.8 % on a 0.2 rad step
    # (evaluation/reports/axis_response_compare.json), so the twin's plant family was missing the
    # oscillatory mode a policy has to survive on hardware (goal 12 "dynamics errors", goal 21
    # "record the difference").  zeta == 1 keeps the model exactly as it was; the underdamped tail
    # only exists when the range is opened below 1.
    damping_ratio_range: tuple[float, float] = (1.0, 1.0)
    # Command path (goal §11's four latency channels, §12's "CAN latency", §13's "CAN delay 0-20 ms").
    # The NUC's control loop was measured at 19-20 Hz (configs/domain_randomization.yaml
    # command_path.control_hz), so the firmware *holds* each reference for ~50 ms, and the command crosses
    # ROS -> CAN -> firmware with another 0-30 ms.  Both engines used to run the whole chain at the 100 Hz
    # control tick, i.e. the actuator never saw a held command and the loop was 5x faster than the robot's.
    # (0.0, 0.0) keeps that historical behaviour byte for byte (the delivered checkpoint's task).
    command_period_s: tuple[float, float] = (0.0, 0.0)
    cmd_latency_s: tuple[float, float] = (0.0, 0.0)
    max_projectiles: int = 4
    live_dr_axes: tuple[str, ...] = ("distance", "spin", "spin_reversal", "latency", "depth_noise",
                                     "lateral_noise", "yaw_noise", "dropout", "bullet_speed",
                                     "fire_delay", "inertia_scale", "friction_scale")
    # DR curriculum strength (goal 13: DR0 no randomization -> DR6 compound strong DR).  1.0 keeps
    # the configured ranges; 0.0 collapses every *deviation* onto its midpoint while the task axes
    # (distance, spin) stay untouched.  configs/curriculum.yaml owns the ladder and the trainer sets
    # this per stage, so early stages do not have to learn aim and robustness at the same time.
    dr_scale: float = 1.0

    def __post_init__(self) -> None:
        if self.control_hz <= 0 or self.physics_substeps < 1:
            raise ValueError("control_hz must be positive and physics_substeps >= 1")
        if not (0.0 < self.damping_ratio_range[0] <= self.damping_ratio_range[1] <= 1.5):
            raise ValueError("damping_ratio_range must lie inside (0, 1.5]")
        # the step loop also raises on an unknown mode, but only once a step ran and only inside the
        # target_motion != "static" branch, so a typo could sit in a config for a whole run.  Fail
        # where the value is set (goal 14/36: a config error must surface early).
        if self.target_motion not in TARGET_MOTION_MODES:
            raise ValueError(f"unknown target_motion {self.target_motion!r}; "
                             f"expected one of {TARGET_MOTION_MODES}")
        if self.static_gate_estimator not in ("id", "tracker"):
            raise ValueError(f"unknown static_gate_estimator {self.static_gate_estimator!r}; "
                             f"expected 'id' or 'tracker'")
        if self.static_gate_omega is not None:
            if not self.static_gate_omega > 0.0:
                raise ValueError("static_gate_omega must be positive when set")
            if self.static_gate_dwell_s < 0.0:
                raise ValueError("static_gate_dwell_s must be >= 0")
            # the bridge and the harness both gate only the ring bases (the analytic base is what the
            # correction is measured against); a gate on "cv"/"none" would silently never apply
            if self.base_lead not in ("ring", "ring_track"):
                raise ValueError("static_gate_omega only applies to the ring bases "
                                 f"(base_lead={self.base_lead!r})")
        for name in ("distance_m", "spin_rad_s", "depth_sigma_frac", "lateral_sigma_px",
                     "yaw_sigma_deg"):
            lo, hi = getattr(self, name)
            if lo > hi:
                raise ValueError(f"{name} must be an ordered pair")

    @property
    def dt(self) -> float:
        return 1.0 / self.control_hz

    @property
    def episode_steps(self) -> int:
        return int(round(self.episode_seconds * self.control_hz))


class ChainVecEnv:
    """Vectorised chain environment.  ``step`` takes ``[dx, dy, dz, fire]`` per environment."""

    obs_dim = OBS_DIM
    critic_obs_dim = CRITIC_OBS_DIM

    def __init__(self, num_envs: int = 256, cfg: ChainVecCfg | None = None, seed: int = 0,
                 device: str | torch.device = "cuda", robot_cfg: dict | None = None) -> None:
        self.cfg = cfg or ChainVecCfg()
        self.num_envs = int(num_envs)
        self.device = torch.device(device)
        self.robot = robot_cfg or load_config("robot")
        self.g = torch.Generator(device=self.device)
        self.g.manual_seed(int(seed))
        # A separate stream for the closed-loop shape axis.  It has to be separate because the spin
        # reversal above is drawn from this generator every step: spending one extra draw in reset for
        # damping would move every later reversal and silently invalidate checkpoints trained earlier.
        self.g_shape = torch.Generator(device=self.device)
        self.g_shape.manual_seed(int(seed) ^ 0x5F356495)
        self._alloc()
        self.reset()

    # -- helpers ---------------------------------------------------------------------------
    def _f(self, *shape) -> torch.Tensor:
        return torch.zeros(*shape, device=self.device, dtype=torch.float32)

    def _rand(self, *shape) -> torch.Tensor:
        return torch.rand(*shape, device=self.device, generator=self.g)

    def _randn(self, *shape) -> torch.Tensor:
        return torch.randn(*shape, device=self.device, generator=self.g)

    def _uniform(self, span: tuple[float, float], n: int) -> torch.Tensor:
        lo, hi = span
        return lo + (hi - lo) * self._rand(n)

    def _log_uniform(self, span: tuple[float, float], n: int) -> torch.Tensor:
        lo, hi = math.log(span[0]), math.log(span[1])
        return (lo + (hi - lo) * self._rand(n)).exp()

    def _scaled(self, span: tuple[float, float], n: int) -> torch.Tensor:
        """Uniform over ``span`` with the deviation from its midpoint scaled by ``dr_scale``.

        ``dr_scale=0`` collapses to the midpoint (goal 13's DR0: no randomization) while leaving the
        task axes -- distance, spin -- untouched, because those are the curriculum, not the DR.
        """

        lo, hi = float(span[0]), float(span[1])
        mid, half = 0.5 * (lo + hi), 0.5 * (hi - lo) * float(self.cfg.dr_scale)
        return mid + (2.0 * self._rand(n) - 1.0) * half

    def _pid_gains(self, axis: str) -> tuple[dict, dict]:
        block = self.robot["gimbal"][axis]
        return block["angle_pid"], block["velocity_pid"]

    def _command_path(self, yaw_ref: torch.Tensor,
                      pitch_ref: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Zero-order hold plus transport on the reference the firmware receives (goal §11/§12/§13).

        The delivered chain is NUC (measured 19-20 Hz) -> ROS -> CAN -> firmware, so what the actuator
        actually gets is the *last command that arrived*, held until the next one: the reference is not a
        100 Hz signal.  Both engines used to feed the policy's reference straight into the loop at the
        control rate, so the training world had a 5x faster command path than the robot.

        The hold and the transport both apply to the command, so the applied reference is also what the
        loop, the tracking-error metric and the fire gate should use -- on the robot the gate runs on the
        NUC, i.e. against the command it sent.  ``(0.0, 0.0)`` returns the input untouched.
        """

        cfg = self.cfg
        if cfg.command_period_s == (0.0, 0.0) and cfg.cmd_latency_s == (0.0, 0.0):
            return yaw_ref, pitch_ref
        if not hasattr(self, "cmd_ref_yaw"):
            self.cmd_ref_yaw = yaw_ref.clone()
            self.cmd_ref_pitch = pitch_ref.clone()
        self.cmd_ref_history.append(torch.stack((yaw_ref, pitch_ref), dim=-1))
        keep = int(self.cmd_latency_steps.max().item()) + 2
        while len(self.cmd_ref_history) > keep:
            self.cmd_ref_history.pop(0)
        self.cmd_ref_timer = self.cmd_ref_timer - 1.0
        due = self.cmd_ref_timer <= 0.0
        depth = len(self.cmd_ref_history)
        source = (depth - 1 - self.cmd_latency_steps).clamp_min(0)
        delayed = torch.stack(self.cmd_ref_history, dim=0)[source,
                                                           torch.arange(self.num_envs,
                                                                        device=self.device)]
        self.cmd_ref_yaw = torch.where(due, delayed[:, 0], self.cmd_ref_yaw)
        self.cmd_ref_pitch = torch.where(due, delayed[:, 1], self.cmd_ref_pitch)
        self.cmd_ref_timer = torch.where(due, self.cmd_steps.float(), self.cmd_ref_timer)
        return self.cmd_ref_yaw, self.cmd_ref_pitch

    def _close_loop(self, yaw_ref: torch.Tensor, pitch_ref: torch.Tensor, dt: float) -> None:
        """Track the reference through the *measured* closed-loop lag.

        The twin does not re-implement the PID + motor chain: the real chain's closed-loop
        bandwidth was measured (0.8-1.9 Hz, ``configs/domain_randomization.yaml``) and is
        randomised here, so the policy learns to cope with the lag rather than with one particular
        controller.  The fidelity reference for the full PID + PhysX plant is
        ``gimbal_lab/scripts/isaac_gimbal_chain.py``; docs/PHASE1_2_REPORT.md records why the twin
        takes this shortcut and what it costs.
        """

        omega = 2.0 * math.pi * self.bandwidth_hz
        # Two branches, one plant family (goal 6/21).  zeta == 1 is the historical
        # first-order lag, kept bit-for-bit so every checkpoint trained against it stays
        # comparable; a per-step gain is a fixed-point map and cannot overshoot at any gain.
        # zeta < 1 switches to a velocity-limited second-order loop, which is what lets the
        # twin reproduce the real axis' overshoot (25.8 % on a 0.2 rad step,
        # evaluation/reports/axis_response_compare.json).
        if self._all_critical_damped:
            self.lag_yaw = None
            self.lag_pitch = None
            alpha = (1.0 - torch.exp(-omega * dt)).clamp(0.0, 1.0)
            yaw_want = (yaw_ref - self.yaw) * alpha + self.yaw
            pitch_want = (pitch_ref - self.pitch) * alpha + self.pitch
        else:
            if getattr(self, "lag_yaw", None) is None:
                self.lag_yaw = self.yaw.clone()
                self.lag_pitch = self.pitch.clone()
                self.lag_yaw_rate = torch.zeros_like(self.yaw)
                self.lag_pitch_rate = torch.zeros_like(self.pitch)
            zeta = self.damping_ratio.clamp(0.2, 1.0)
            wn = omega / (1.0 - 0.25 * (1.0 - zeta) ** 2).clamp_min(1e-6)
            gain = wn * wn
            # semi-implicit: rate first, then angle, so a stiff wn stays stable at 100 Hz
            self.lag_yaw_rate = (self.lag_yaw_rate + gain * (yaw_ref - self.lag_yaw) * dt) / (
                1.0 + 2.0 * zeta * wn * dt)
            self.lag_pitch_rate = (self.lag_pitch_rate + gain * (pitch_ref - self.lag_pitch) * dt) / (
                1.0 + 2.0 * zeta * wn * dt)
            self.lag_yaw = self.lag_yaw + self.lag_yaw_rate * dt
            self.lag_pitch = self.lag_pitch + self.lag_pitch_rate * dt
            yaw_want = self.lag_yaw
            pitch_want = self.lag_pitch
        rate_cap = self.rate_max * dt
        yaw_want = self.yaw + (yaw_want - self.yaw).clamp(-rate_cap, rate_cap)
        pitch_want = self.pitch + (pitch_want - self.pitch).clamp(-rate_cap, rate_cap)
        new_yaw_rate = (yaw_want - self.yaw) / dt
        new_pitch_rate = (pitch_want - self.pitch) / dt
        if self._any_second_order:
            # the inner (rate) loop has its own bandwidth: a real axis cannot change speed
            # instantly, which is what makes the gate open at a different target phase
            alpha2 = (1.0 - torch.exp(-2.0 * math.pi * self.rate_bandwidth_hz * dt)).clamp(0.0, 1.0)
            inner_y = self.yaw_rate + (new_yaw_rate - self.yaw_rate) * alpha2
            inner_p = self.pitch_rate + (new_pitch_rate - self.pitch_rate) * alpha2
            new_yaw_rate = torch.where(self.second_order, inner_y, new_yaw_rate)
            new_pitch_rate = torch.where(self.second_order, inner_p, new_pitch_rate)
        acc_cap = self.acc_max * dt
        self.yaw_rate = self.yaw_rate + (new_yaw_rate - self.yaw_rate).clamp(-acc_cap, acc_cap)
        self.pitch_rate = self.pitch_rate + (new_pitch_rate - self.pitch_rate).clamp(-acc_cap,
                                                                                    acc_cap)
        if self.cfg.dr_extra:
            # viscous damping (goal 12) and gear backlash (goal 12): damping bleeds rate, backlash
            # swallows motion requests smaller than the lash
            damp = (1.0 - 0.15 * self.damping_scale * dt * 100.0).clamp_min(0.0)
            self.yaw_rate = self.yaw_rate * damp
            self.pitch_rate = self.pitch_rate * damp
            small_y = self.yaw_rate.abs() * dt < self.backlash_rad
            small_p = self.pitch_rate.abs() * dt < self.backlash_rad
            self.yaw_rate = torch.where(small_y, torch.zeros_like(self.yaw_rate), self.yaw_rate)
            self.pitch_rate = torch.where(small_p, torch.zeros_like(self.pitch_rate),
                                          self.pitch_rate)
        self.yaw = self.yaw + self.yaw_rate * dt
        self.pitch = self.pitch + self.pitch_rate * dt

    def _obs(self) -> torch.Tensor:
        from common.observations.builder import ObsNormalization

        norm = ObsNormalization()
        plates_range = (self.meas[:, :3] - self._muzzle()).norm(dim=-1)
        conf = torch.where(self.meas_valid,
                           (1.0 - plates_range / 12.0).clamp(0.05, 0.99),
                           torch.zeros_like(plates_range))
        valid = self.meas_valid.float()
        age = self.meas_age.clamp(0.0, self.cfg.max_measurement_age_s)
        base = torch.stack((
            self.meas[:, 0] / norm.pos_scale_m,
            self.meas[:, 1] / norm.pos_scale_m,
            self.meas[:, 2] / norm.pos_scale_m,
            torch.sin(self.meas[:, 3]),
            torch.cos(self.meas[:, 3]),
            conf,
            valid,
            age / norm.age_scale_s,
            self.yaw / norm.angle_scale_rad,
            self.pitch / norm.angle_scale_rad,
            self.yaw_rate / norm.rate_scale_rad_s,
            self.pitch_rate / norm.rate_scale_rad_s,
            self.yaw_rate / norm.rate_scale_rad_s,
            self.pitch_rate / norm.rate_scale_rad_s,
            self.bullet_speed / norm.bullet_speed_scale_mps,
            self.fire_delay / norm.fire_delay_scale_s,
            torch.full_like(valid, self.cfg.dt / norm.dt_scale_s),
        ), dim=-1)
        obs = torch.cat((base, self.prev_action), dim=-1)
        return obs.clamp(-norm.clip, norm.clip)

    def _critic_obs(self, obs: torch.Tensor) -> torch.Tensor:
        """Privileged group (goal §5).  Only ever fed to the critic."""

        plates, _ = self._plates()
        nearest = (plates - self._muzzle()[:, None, :]).norm(dim=-1).argmin(dim=-1)
        rows = torch.arange(self.num_envs, device=self.device)
        privileged = torch.stack((
            self.centre[:, 0] / 10.0, self.centre[:, 1] / 10.0, self.centre[:, 2] / 10.0,
            torch.zeros_like(self.centre[:, 0]), torch.zeros_like(self.centre[:, 0]),
            torch.zeros_like(self.centre[:, 0]),                       # target moves only by spin
            self.spin * self.spin_dir / 20.0,
            self.radius / 0.3205,
            torch.sin(self.phase), torch.cos(self.phase),
            self.yaw_rate / 10.0, self.pitch_rate / 10.0,
            self.meas_age / 0.12,
            self.fire_delay / 0.02,
            self.bullet_speed / 30.0,
            self.inertia_yaw / 0.20,
            self.friction_yaw / 0.012,
            self.gravity_pitch / 0.28,
        ), dim=-1)
        return torch.cat((obs, privileged), dim=-1)

    def _alloc(self) -> None:
        n, dev = self.num_envs, self.device
        cfg = self.cfg
        self.t = self._f(n)
        self.step_count = torch.zeros(n, dtype=torch.long, device=dev)
        # target
        self.centre = self._f(n, 3)
        self.spin = self._f(n)
        self.spin_base = self._f(n)
        self.spin_dir = self._f(n)
        self.phase = self._f(n)
        self.radius = self._f(n)
        # gimbal
        self.yaw, self.pitch = self._f(n), self._f(n)
        self.yaw_rate, self.pitch_rate = self._f(n), self._f(n)
        self.int_yaw, self.int_pitch = self._f(n), self._f(n)
        self.torque_yaw, self.torque_pitch = self._f(n), self._f(n)
        self.prev_torque_yaw, self.prev_torque_pitch = self._f(n), self._f(n)
        # plant / actuator per-env randomisation
        self.inertia_yaw, self.inertia_pitch = self._f(n), self._f(n)
        self.friction_yaw, self.friction_pitch = self._f(n), self._f(n)
        self.torque_limit_yaw, self.torque_limit_pitch = self._f(n), self._f(n)
        self.gravity_pitch = self._f(n)
        # closed-loop tracking model: the measured real bandwidth (configs/domain_randomization)
        self.bandwidth_hz = self._f(n)
        self.rate_max = self._f(n)
        self.acc_max = self._f(n)
        self.second_order = torch.zeros(n, dtype=torch.bool, device=dev)
        # decisions that only change when the per-env draw changes (i.e. at reset), evaluated once
        # there because reading a device tensor from Python synchronises -- see refresh_loop_flags()
        self._all_critical_damped = True
        self._any_second_order = False
        self.rate_bandwidth_hz = self._f(n)
        self.damping_ratio = self._f(n)
        # sensor
        self.latency_steps = torch.zeros(n, dtype=torch.long, device=dev)
        self.cmd_steps = torch.ones(n, dtype=torch.long, device=dev)
        self.cmd_latency_steps = torch.zeros(n, dtype=torch.long, device=dev)
        self.cmd_ref_timer = torch.zeros(n, dtype=torch.float32, device=dev)
        self.meas_capture_t = torch.zeros(n, dtype=torch.float32, device=dev)
        self.depth_sigma = self._f(n)
        self.lateral_sigma = self._f(n)
        self.yaw_sigma = self._f(n)
        self.depth_bias = self._f(n)
        self.xyz_bias = self._f(n, 3)
        self.frame_period = torch.ones(n, dtype=torch.long, device=dev)
        self.frame_countdown = torch.zeros(n, dtype=torch.long, device=dev)
        self.burst_left = torch.zeros(n, dtype=torch.long, device=dev)
        self.meas = self._f(n, 4)                 # x, y, z, armor_yaw
        # Which armour plate the held measurement came from.  The sampler always knew this
        # (``best`` in _sample_measurement); it was simply never exposed.  B1's rate channel can be
        # reconstructed exactly from it -- ``armor_yaw - index * spacing`` is the ring phase -- which
        # is the option the real bridge has too, because it consumes the tracker's ``armor_id``.
        # Read-only: nothing in _obs() touches it and it draws no random numbers, so the stream every
        # existing checkpoint was trained against is unchanged (tests/test_plant_damping.py pins that
        # class of invariance for the neighbouring axis).
        self.meas_plate_index = torch.zeros(n, dtype=torch.long, device=dev)
        self.meas_age = self._f(n)
        self.meas_valid = torch.zeros(n, dtype=torch.bool, device=dev)
        self.meas_prev = self._f(n, 3)            # previous valid measurement (for the CV lead)
        self.meas_prev_t = self._f(n)
        self.meas_has_prev = torch.zeros(n, dtype=torch.bool, device=dev)
        self.meas_hist = self._f(n, cfg.ring_history, 3)
        self.meas_hist_t = self._f(n, cfg.ring_history)
        self.meas_hist_count = torch.zeros(n, dtype=torch.long, device=dev)
        self.bullet_speed = self._f(n)
        self.fire_delay = self._f(n)
        # actions / weapons
        self.prev_action = self._f(n, 4)
        self.fire_timer = self._f(n)
        self.fire_pending = self._f(n)
        self.pending_dir = self._f(n, 3)
        self.pending_origin = self._f(n, 3)
        self.proj_pos = self._f(n, cfg.max_projectiles, 3)
        self.proj_vel = self._f(n, cfg.max_projectiles, 3)
        self.proj_age = self._f(n, cfg.max_projectiles)
        self.proj_alive = torch.zeros(n, cfg.max_projectiles, dtype=torch.bool, device=dev)
        # metrics / bookkeeping
        self.hits = self._f(n)
        self.center_hits = self._f(n)
        self.shots = self._f(n)
        self.misses = self._f(n)
        self.ep_reward = self._f(n)
        self.joint_limit_events = self._f(n)
        self.saturated = self._f(n)
        self.fire_while_invalid = self._f(n)
        # goal 18/35: per-component reward accounting and time-to-first-hit, so a run can be read
        # without guessing which term dominated.
        for name in ("rc_hit", "rc_center", "rc_miss", "rc_valid_fire", "rc_ammo", "rc_saturation",
                     "rc_joint_limit", "rc_jerk", "rc_impact_shaping", "rc_aim_quality",
                     "rc_correction", "rc_static_correction", "rc_misaligned_fire"):
            setattr(self, name, self._f(n))
        self.first_hit_time = torch.full((n,), float("nan"), device=self.device)
        self.aim_dir_last = self._f(n, 3)
        self.pid_gain_scale = self._f(n)
        self.dispersion_rad = self._f(n)
        self.plate_active = torch.ones(n, N_ARMOR, device=self.device, dtype=torch.bool)
        self.spin_accel = self._f(n)
        self.target_vel = self._f(n, 3)
        self.target_accel = self._f(n, 3)
        self.motion_omega = self._f(n)
        self.motion_duty = self._f(n)
        self.range_centre = self._f(n)
        # goal 18 metrics that need per-episode bookkeeping
        self.last_valid_t = self._f(n)
        self.recovery_sum = self._f(n)
        self.recovery_count = self._f(n)
        self.waiting_first_frame = torch.ones(n, device=self.device, dtype=torch.bool)
        self.valid_frames = self._f(n)
        # extra DR axes (goal 12, only live with dr_extra): mass / damping / backlash / muzzle offset.
        # The ranges are engineering assumptions from configs/domain_randomization.yaml's
        # `spec_only_not_wired` block -- they are *not* bench-calibrated, which the report says.
        self.mass_frac = torch.ones(n, device=self.device)      # neutral unless dr_extra draws them
        self.damping_scale = torch.ones(n, device=self.device)
        # per-env PnP dropout rate (goal 12/13); stays exactly `dropout_p` unless dropout_p_max is set
        self.dropout_rate = torch.full((n,), float(cfg.dropout_p), device=self.device)
        # spurious-target episode state (measured model above); neutral unless spurious_rate_per_s > 0
        self.spurious_left = self._f(n)
        self.spurious_wait = self._f(n)
        self.spurious_amp = self._f(n)
        self.spurious_rate = self._f(n)
        self.backlash_rad = self._f(n)
        self.muzzle_offset = self._f(n, 3)
        self.bore_tilt = self._f(n, 2)
        self.aim_error_deg = self._f(n)
        self.yaw_track_error_deg = self._f(n)
        self.pitch_track_error_deg = self._f(n)
        self.tracking_error_deg = self._f(n)
        self.sensor_history: list[torch.Tensor] = []
        self.max_history = max(2, int(math.ceil(cfg.max_latency_s / cfg.dt)) + 2)

    # -- episode lifecycle -----------------------------------------------------------------
    def reset(self, env_ids=None):
        cfg = self.cfg
        idx = torch.arange(self.num_envs, device=self.device) if env_ids is None else env_ids
        n = int(idx.numel())
        u, lu = self._uniform, self._log_uniform
        self.t[idx] = 0.0
        self.step_count[idx] = 0
        distance = lu(cfg.distance_m, n)
        if cfg.near_frac > 0.0 or cfg.far_frac > 0.0:
            draw = self._rand(n)
            near = draw < cfg.near_frac
            far = (draw >= cfg.near_frac) & (draw < cfg.near_frac + cfg.far_frac)
            distance = torch.where(near, lu(cfg.near_range_m, n), distance)
            distance = torch.where(far, lu(cfg.far_range_m, n), distance)
        self.centre[idx, 0] = distance
        self.centre[idx, 1] = 0.0
        self.centre[idx, 2] = cfg.plate_height_m
        if cfg.target_motion != "static":
            speed = u(cfg.target_speed_mps, n)
            # heading band around +-90 deg: mostly lateral travel with a small depth component, which
            # is what the goal's stages 1-2 describe (range stays meaningful)
            band = math.radians(float(cfg.target_heading_band_deg))
            side = torch.where(self._rand(n) < 0.5, -1.0, 1.0)
            heading = side * (math.pi / 2.0) + (2.0 * self._rand(n) - 1.0) * band
            self.target_vel[idx, 0] = speed * torch.cos(heading)
            self.target_vel[idx, 1] = speed * torch.sin(heading)
            self.target_vel[idx, 2] = 0.0
            self.range_centre[idx] = self.centre[idx, 0]
            if cfg.target_motion == "constant_accel":
                # goal 9 asks for constant-acceleration translation: start at rest and accelerate
                # sideways at a fixed rate (the direction is the lateral heading drawn above)
                self.target_vel[idx] = torch.zeros(3, device=self.device)
                accel = u(cfg.target_accel_mps2, n)
                self.target_accel[idx, 0] = accel * torch.sign(torch.cos(heading))
                self.target_accel[idx, 1] = accel * torch.sign(torch.sin(heading))
                self.target_accel[idx, 2] = 0.0
            self.motion_omega[idx] = 2.0 * math.pi * u((0.2, 0.8), n)
            self.motion_duty[idx] = u((0.4, 0.6), n)
        self.radius[idx] = cfg.ring_radius_m * self._scaled(cfg.ring_radius_frac_range, n)
        # drawn last on purpose: adding an axis must not shift the random stream every earlier
        # experiment was measured with (the flip draw above is stream-sensitive)
        lo, hi = cfg.damping_ratio_range
        mid, half = 0.5 * (lo + hi), 0.5 * (hi - lo) * float(cfg.dr_scale)
        U = torch.rand(n, device=self.device, generator=self.g_shape)
        self.damping_ratio[idx] = mid + half * (2.0 * U - 1.0)
        self.spin[idx] = u(cfg.spin_rad_s, n)
        if cfg.static_frac > 0.0:
            slow = self._rand(n) < cfg.static_frac
            slow_spin = u((0.0, cfg.static_spin_max_rad_s), n)
            self.spin[idx] = torch.where(slow, slow_spin, self.spin[idx])
        if cfg.two_plate_frac > 0.0:
            two = self._rand(n) < cfg.two_plate_frac
            self.plate_active[idx, 1] = ~two          # keep plates 0 and 2 (opposite each other)
            self.plate_active[idx, 3] = ~two
        if cfg.spin_accel_max > 0.0:
            self.spin_accel[idx] = (2.0 * self._rand(n) - 1.0) * cfg.spin_accel_max
        self.spin_base[idx] = self.spin[idx].clone()
        self.spin_dir[idx] = torch.where(self._rand(n) < 0.75, 1.0, -1.0)
        self.phase[idx] = self._rand(n) * 2.0 * math.pi
        self.yaw[idx] = u((-0.4, 0.4), n)
        self.pitch[idx] = u((-0.1, 0.1), n)
        for name in ("yaw_rate", "pitch_rate", "int_yaw", "int_pitch", "torque_yaw",
                     "torque_pitch", "prev_torque_yaw", "prev_torque_pitch"):
            getattr(self, name)[idx] = 0.0
        dyn = self.robot["dynamics"]
        gim = self.robot["gimbal"]
        s = self._scaled
        self.inertia_yaw[idx] = float(dyn["inertia_yaw_kg_m2"]) * s((0.8, 1.2), n)
        self.inertia_pitch[idx] = float(dyn["inertia_pitch_kg_m2"]) * s((0.8, 1.2), n)
        self.friction_yaw[idx] = float(dyn["friction_yaw_nm"]) * s((0.5, 2.0), n)
        self.friction_pitch[idx] = float(dyn["friction_pitch_nm"]) * s((0.5, 2.0), n)
        self.torque_limit_yaw[idx] = float(gim["yaw"]["torque_limit_nm"])
        self.torque_limit_pitch[idx] = float(gim["pitch"]["torque_limit_nm"])
        self.gravity_pitch[idx] = float(dyn["gravity_torque_pitch_nm"]) * s((0.8, 1.2), n)
        # Wider than the measured 0.8-1.9 Hz on purpose: the twin's first-order lag and a real
        # PID-driven axis differ, and the sim2sim gap showed the policy must not depend on one
        # particular closed-loop shape.
        self.bandwidth_hz[idx] = s(cfg.bandwidth_hz_range, n)
        self.rate_max[idx] = s((1.6, 3.0), n)
        self.acc_max[idx] = s((60.0, 200.0), n)
        if cfg.dr_extra:
            # PID-gain-equivalent DR (goal 12/13: "PID gain +-20%"): scale the closed-loop bandwidth
            # and the acceleration ceiling together, which is what a gain change does to this plant.
            self.pid_gain_scale[idx] = s((0.8, 1.2), n)
            self.bandwidth_hz[idx] = self.bandwidth_hz[idx] * self.pid_gain_scale[idx]
            self.acc_max[idx] = self.acc_max[idx] * self.pid_gain_scale[idx]
            self.dispersion_rad[idx] = torch.deg2rad(s((0.0, 0.17), n))   # 0-3 mrad
            # the four remaining configured axes (assumed ranges, pending bench data)
            self.mass_frac[idx] = s((0.7, 1.3), n)
            self.damping_scale[idx] = s((0.4, 2.0), n)
            self.backlash_rad[idx] = s((0.0, 0.002), n)                   # 0-2 mrad gear backlash
            self.muzzle_offset[idx] = s((-0.005, 0.005), n)[:, None]      # +-5 mm muzzle mount error
            self.bore_tilt[idx] = torch.deg2rad(s((-0.2, 0.2), n))[
                :, None]                                                  # +-0.2 deg alignment
            # heavier robot -> more gravity torque and inertia
            self.inertia_yaw[idx] = self.inertia_yaw[idx] * self.mass_frac[idx]
            self.inertia_pitch[idx] = self.inertia_pitch[idx] * self.mass_frac[idx]
            self.gravity_pitch[idx] = self.gravity_pitch[idx] * self.mass_frac[idx]
        self.second_order[idx] = self._rand(n) < cfg.second_order_fraction * float(cfg.dr_scale)
        self.rate_bandwidth_hz[idx] = s(cfg.rate_bandwidth_hz, n)
        self.latency_steps[idx] = (s((cfg.min_latency_s, cfg.max_latency_s), n)
                                   / cfg.dt).round().long()
        if cfg.command_period_s != (0.0, 0.0) or cfg.cmd_latency_s != (0.0, 0.0):
            # Only draw when the axis is on.  ``_scaled`` consumes the generator even for a zero-width
            # range, and every draw after it shifts: adding two calls here unconditionally moved the
            # Static row from 0.668 to 0.707 on the same seeds.  The project's rule is that an axis which
            # is off must not touch the RNG stream, so the recorded artefacts stay reproducible.
            self.cmd_steps[idx] = (s(cfg.command_period_s, n) / cfg.dt).round().long().clamp_min(1)
            self.cmd_latency_steps[idx] = (s(cfg.cmd_latency_s, n) / cfg.dt).round().long().clamp_min(0)
        self.cmd_ref_timer[idx] = 0.0
        self.depth_sigma[idx] = s(cfg.depth_sigma_frac, n)
        self.lateral_sigma[idx] = s(cfg.lateral_sigma_px, n)
        self.yaw_sigma[idx] = torch.deg2rad(s(cfg.yaw_sigma_deg, n))
        self.depth_bias[idx] = u((-0.02, 0.02), n)
        # goal 12/13 dropout DR: with dropout_p_max unset this is exactly `dropout_p * dr_scale`,
        # i.e. byte-identical to the previous wiring; with it set, each env draws its own rate from
        # [dropout_p, dropout_p_max] so one run covers the configured 0-10 % band.
        scale = float(cfg.dr_scale)
        band = max(0.0, float(cfg.dropout_p_max) - float(cfg.dropout_p))
        if band > 0.0:
            self.dropout_rate[idx] = float(cfg.dropout_p) * scale + band * scale * self._rand(n)
        else:
            # no band configured -> do not touch the generator, so every existing seeded run keeps
            # the exact stream it had before this option existed
            self.dropout_rate[idx] = float(cfg.dropout_p) * scale
        self.xyz_bias[idx] = s((-0.01, 0.01), n)[:, None]
        self.frame_period[idx] = (1.0 / u(cfg.camera_hz_range, n) / cfg.dt).round().long().clamp_min(1)
        self.frame_countdown[idx] = 0
        self.burst_left[idx] = 0
        if cfg.spurious_rate_per_s > 0.0 or cfg.spurious_rate_max > 0.0:
            # a stationary Poisson process: no simultaneous burst of false targets at t = 0 (all envs
            # starting an episode on the first step would make the measured duty cycle ~4x too high)
            # Band semantics match the dropout axis: with `spurious_rate_max` set, each env draws its own
            # rate from [per_s, max] (scaled by dr_scale); with it unset this is exactly
            # `spurious_rate_per_s * dr_scale` and the generator is not touched, so every earlier seeded
            # run keeps its stream.
            band = max(0.0, float(cfg.spurious_rate_max) - float(cfg.spurious_rate_per_s))
            if band > 0.0:
                self.spurious_rate[idx] = (float(cfg.spurious_rate_per_s) * scale
                                           + band * scale * self._rand(n)).clamp_min(1e-6)
            else:
                self.spurious_rate[idx] = max(float(cfg.spurious_rate_per_s) * scale, 0.0)
            self.spurious_left[idx] = 0.0
            self.spurious_wait[idx] = (-torch.log(self._rand(n).clamp_min(1e-6))
                                       / self.spurious_rate[idx])
        self.meas[idx] = 0.0
        self.meas_age[idx] = cfg.max_latency_s
        self.meas_valid[idx] = False
        self.meas_prev[idx] = 0.0
        self.meas_prev_t[idx] = 0.0
        self.meas_has_prev[idx] = False
        self.meas_hist[idx] = 0.0
        self.meas_hist_t[idx] = 0.0
        self.meas_hist_count[idx] = 0
        if hasattr(self, "trk_phase"):
            # The ring tracker is per-episode state: without this the phase/time bases survive a reset, so
            # the first fresh frame of an episode measures its phase difference against the previous
            # episode's clock (`dt_frame` then hits the 1 ms floor) and the rate spikes once per reset.
            self.trk_init[idx] = False
            self.trk_omega[idx] = 0.0
            self.trk_t[idx] = self.t[idx]
            self.trk_frame_t[idx] = self.t[idx]
            self.trk_anchor_t = getattr(self, "trk_anchor_t", self.t.clone())
            self.trk_anchor_t[idx] = self.t[idx]
        if hasattr(self, "gate_closed_steps"):
            # The gate's own clock, window and dwell deliberately survive a reset -- the robot's estimator
            # is one sliding window over a continuous stream -- but the *metric* is per episode like every
            # other number `_info()` reports.
            self.gate_closed_steps[idx] = 0.0
        self.bullet_speed[idx] = cfg.bullet_speed_mps * (
            1.0 + cfg.bullet_speed_spread * float(cfg.dr_scale) * (2.0 * self._rand(n) - 1.0))
        self.fire_delay[idx] = s((0.0, 0.02), n)
        self.prev_action[idx] = 0.0
        self.fire_timer[idx] = 0.0
        self.fire_pending[idx] = 0.0
        for name in ("hits", "center_hits", "shots", "misses", "ep_reward", "joint_limit_events",
                     "saturated", "fire_while_invalid", "rc_hit", "rc_center", "rc_miss",
                     "rc_valid_fire", "rc_ammo", "rc_saturation", "rc_joint_limit", "rc_jerk",
                     "rc_impact_shaping", "rc_aim_quality", "rc_correction",
                     "rc_static_correction", "rc_misaligned_fire"):
            getattr(self, name)[idx] = 0.0
        self.first_hit_time[idx] = float("nan")
        self.last_valid_t[idx] = 0.0
        self.recovery_sum[idx] = 0.0
        self.recovery_count[idx] = 0.0
        self.waiting_first_frame[idx] = True
        self.valid_frames[idx] = 0.0
        self.proj_alive[idx] = False
        self.proj_age[idx] = 0.0
        # last aim direction we actually commanded, so a missing frame coasts instead of aiming at
        # the origin (see step(): when meas_valid is False the measurement still holds the reset value)
        self.aim_dir_last[idx] = torch.tensor([1.0, 0.0, 0.0], device=self.device)
        self.sensor_history = []
        self.cmd_ref_history: list[torch.Tensor] = []
        self.refresh_loop_flags()
        obs = self._obs()
        return obs.cpu().numpy(), self._critic_obs(obs).cpu().numpy()

    def refresh_loop_flags(self) -> None:
        """Recompute the closed-loop shape decisions that _close_loop branches on.

        Those branches depend only on the per-environment draws, which change at reset, so evaluating
        them here replaces two device-to-host synchronisations *per control step* with two per episode.
        A step is launch-bound (only about 11 % of its CUDA wall time is kernel time), so those syncs
        are pure overhead.  Anything that writes the damping_ratio or second_order tensors outside
        reset() must call this (or set the value through the config, which reset reads).
        """

        self._all_critical_damped = bool((self.damping_ratio >= 1.0).all())
        self._any_second_order = bool(self.second_order.any())

    # -- geometry / sensing ------------------------------------------------------------------
    def _plates(self, centre=None, phase=None, radius=None):
        centre = self.centre if centre is None else centre
        phase = self.phase if phase is None else phase
        radius = self.radius if radius is None else radius
        offsets = torch.arange(N_ARMOR, device=self.device, dtype=torch.float32) * (
            math.pi / 2.0)
        ang = phase[:, None] + offsets[None, :]
        normals = torch.stack((torch.cos(ang), torch.sin(ang), torch.zeros_like(ang)), dim=-1)
        pos = centre[:, None, :] + radius[:, None, None] * normals
        if self.cfg.two_plate_frac > 0.0:
            inactive = (~self.plate_active)[..., None]
            pos = torch.where(inactive, torch.full_like(pos, -100.0), pos)
        return pos, normals

    def _muzzle(self) -> torch.Tensor:
        bore = torch.stack((torch.cos(self.pitch) * torch.cos(self.yaw),
                            torch.cos(self.pitch) * torch.sin(self.yaw),
                            torch.sin(self.pitch)), dim=-1)
        if self.cfg.dr_extra:
            # barrel alignment error (goal 12): tilt the bore by up to +-0.2 deg in yaw/pitch
            ty, tp = self.bore_tilt[:, 0], self.bore_tilt[:, 1]     # keep them 1-D: adding a column
            tilted = torch.stack((torch.cos(self.pitch) * torch.cos(self.yaw + ty),
                                  torch.cos(self.pitch) * torch.sin(self.yaw + ty),
                                  torch.sin(self.pitch + tp)), dim=-1)  # vector would broadcast to NxN
            bore = tilted / tilted.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        muzzle = self._f(self.num_envs, 3)
        muzzle[:, 2] = self.cfg.plate_height_m
        muzzle = muzzle + 0.12 * bore
        if self.cfg.dr_extra:
            muzzle = muzzle + self.muzzle_offset            # +-5 mm mount error
        return muzzle

    def _sample_measurement(self, plates: torch.Tensor, normals: torch.Tensor,
                            age_steps: torch.Tensor, due: torch.Tensor | None = None) -> None:
        """One camera frame: pick the most face-on plate and corrupt it like PnP does."""

        cfg = self.cfg
        muzzle = self._muzzle()
        rel = plates - muzzle[:, None, :]
        rng = rel.norm(dim=-1).clamp_min(1e-3)
        facing = (normals * (-rel / rng[..., None])).sum(-1)
        score = torch.where(facing > FACING_COS_THRESHOLD, 1.0 / rng, torch.full_like(rng, -1.0))
        best = score.argmax(dim=-1)
        rows = torch.arange(self.num_envs, device=self.device)
        chosen = plates[rows, best]
        chosen_normal = normals[rows, best]
        chosen_range = rng[rows, best]
        facing_best = facing[rows, best]
        visible = (score[rows, best] > 0.0) & (chosen_range <= MAX_PLATE_RANGE_M)
        depth = chosen_range * (1.0 + self.depth_bias
                                + self.depth_sigma * self._randn(self.num_envs))
        sigma_lat = self.lateral_sigma * chosen_range / 1229.0
        direction = (chosen - muzzle) / chosen_range[:, None]
        # perturb laterally (any direction perpendicular to the line of sight)
        perp = torch.cross(direction, torch.tensor([0.0, 0.0, 1.0], device=self.device)
                           .expand_as(direction), dim=-1)
        perp = perp / perp.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        perturbed = muzzle + direction * depth[:, None] + perp * (
            sigma_lat * self._randn(self.num_envs))[:, None]
        armor_yaw = torch.atan2(chosen_normal[:, 1], chosen_normal[:, 0]) + self.yaw_sigma * (
            self._randn(self.num_envs))
        drop = (self._rand(self.num_envs) < self.dropout_rate) & (self.burst_left == 0)
        self.burst_left = torch.where(drop,
                                      torch.randint(cfg.burst_frames[0], cfg.burst_frames[1] + 1,
                                                    (self.num_envs,), device=self.device,
                                                    generator=self.g),
                                      self.burst_left)
        burst = self.burst_left > 0
        self.burst_left = (self.burst_left - burst.long()).clamp_min(0)
        keep = visible & (~drop) & (~burst)
        if cfg.outage_period_s > 0.0 and cfg.outage_len_s > 0.0:
            # the target left the camera's field of view: the held measurement stays, the flag goes
            # invalid and the age keeps growing, exactly like the real loss-of-sight segments
            phase = torch.remainder(self.t, float(cfg.outage_period_s))
            keep = keep & (phase >= float(cfg.outage_len_s))
        if due is not None:
            keep = keep & due
        if cfg.dr_extra:
            # dropout/outlier (goal 10/12): with small probability the frame is a gross outlier --
            # rotate the measured position ~30 deg about the vertical, like the numpy sensor does
            outlier = self._rand(self.num_envs) < 0.02
            ca, sa = math.cos(math.radians(30.0)), math.sin(math.radians(30.0))
            rel = perturbed - muzzle
            rotated = torch.stack((rel[:, 0] * ca - rel[:, 1] * sa,
                                   rel[:, 0] * sa + rel[:, 1] * ca, rel[:, 2]), dim=-1)
            perturbed = torch.where(outlier[:, None], muzzle + rotated, perturbed)
        if cfg.spurious_rate_per_s > 0.0 or cfg.spurious_rate_max > 0.0:
            # the measured spurious-target model (see the cfg docstring): episodes arrive as a Poisson
            # process, last tens to hundreds of milliseconds and rotate the reported direction by a
            # lognormal amplitude with a >90 deg tail.  Off by default.
            self.spurious_left = (self.spurious_left - cfg.dt).clamp_min(0.0)
            self.spurious_wait = self.spurious_wait - cfg.dt
            start = (self.spurious_left <= 0.0) & (self.spurious_wait <= 0.0)
            amp_deg = cfg.spurious_amp_median_deg * torch.exp(
                cfg.spurious_amp_sigma_deg * self._randn(self.num_envs))
            tail = self._rand(self.num_envs) < cfg.spurious_tail_p
            amp_deg = torch.where(tail, 103.3 + 75.3 * self._rand(self.num_envs), amp_deg)
            dur = cfg.spurious_dur_median_s * torch.exp(cfg.spurious_dur_sigma
                                                        * self._randn(self.num_envs))
            wait = -torch.log(self._rand(self.num_envs).clamp_min(1e-6)) / self.spurious_rate.clamp_min(1e-6)
            self.spurious_amp = torch.where(start, torch.deg2rad(amp_deg), self.spurious_amp)
            self.spurious_left = torch.where(start, dur, self.spurious_left)
            self.spurious_wait = torch.where(start, wait, self.spurious_wait)
            active = self.spurious_left > 0.0
            ca, sa = torch.cos(self.spurious_amp), torch.sin(self.spurious_amp)
            rel = perturbed - muzzle
            rotated = torch.stack((rel[:, 0] * ca - rel[:, 1] * sa,
                                   rel[:, 0] * sa + rel[:, 1] * ca, rel[:, 2]), dim=-1)
            perturbed = torch.where(active[:, None], muzzle + rotated, perturbed)
        self.meas = torch.where(keep[:, None], torch.cat((perturbed + self.xyz_bias, armor_yaw[:,
                                      None]), dim=-1), self.meas)
        self.meas_plate_index = torch.where(keep, best, self.meas_plate_index)
        self.meas_valid = keep
        self.meas_age = torch.where(keep, age_steps.float() * cfg.dt,
                                    (self.meas_age + cfg.dt).clamp_max(cfg.max_latency_s))
        # the exposure time of the frame that just arrived: `age_steps` is the transport delay, so this is
        # the same number the robot has in the message timestamp
        self.meas_capture_t = torch.where(keep, self.t - age_steps.float() * cfg.dt, self.meas_capture_t)

    # -- weapons -----------------------------------------------------------------------------
    def _base_lead(self, flight: torch.Tensor) -> torch.Tensor:
        """Analytic lead the policy corrects: constant velocity, or the ring model (Baseline B).

        The ring form uses the measured plate normal (``armor_yaw`` is in the observation) to place
        the centre -- ``centre = plate - R * normal`` -- exactly as the reference tracker does
        (``center = translation + kRadius * armor2center``).  omega comes from the phase difference
        between the two newest measurements about that centre, and the lead rotates the plate by
        ``omega * flight``.  Measurement + own history only; no simulator truth.
        """

        cfg = self.cfg
        if cfg.base_lead == "none" or not cfg.residual_on_analytic_lead:
            return torch.zeros_like(self.meas[:, :3])
        if cfg.base_lead == "cv":
            dt_prev = (self.t - self.meas_prev_t).clamp_min(1e-3)[:, None]
            velocity = torch.where(self.meas_has_prev[:, None],
                                   (self.meas[:, :3] - self.meas_prev) / dt_prev,
                                   torch.zeros_like(self.meas[:, :3]))
            return velocity * flight
        if cfg.base_lead == "ring_track":
            # A *coasting, smoothed* ring tracker: what baseline B does, in vectorised form.  The
            # delivered ring base above only looks at the two newest frames and never coasts, so its
            # per-shot hit rate is 0.480 where B's own tracker reaches 0.540 (measured 2026-09-23).
            # This estimator keeps a centre/phase/omega state, smooths omega with an EMA and keeps
            # predicting while frames are missing.
            if not hasattr(self, "trk_phase"):
                self.trk_centre = self.meas[:, :3].clone()
                self.trk_phase = torch.zeros(self.num_envs, device=self.device)
                self.trk_omega = torch.zeros_like(self.trk_phase)
                self.trk_init = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
                self.trk_t = self.t.clone()
                # time of the last *fresh* frame: the rate's denominator (see cfg.ring_track_frame_dt)
                self.trk_frame_t = self.t.clone()
                self.trk_anchor_t = self.t.clone()
            radius = cfg.ring_radius_m
            yaw = self.meas[:, 3]
            normal = torch.stack((torch.cos(yaw), torch.sin(yaw), torch.zeros_like(yaw)), dim=-1)
            centre = self.meas[:, :3] - radius * normal
            centre = torch.cat((centre[:, :2], self.meas[:, 2:3]), dim=-1)
            phase = torch.atan2(self.meas[:, 1] - centre[:, 1], self.meas[:, 0] - centre[:, 0])
            fresh = self.meas_valid
            if cfg.ring_track_frame_dt:
                # Frame form (2026-09-25).  Two defects lived in this tracker:
                #   * the denominator was one control tick while the numerator spanned a whole camera
                #     frame, inflating the rate by frame/tick = 3-4x at a 24-45 Hz camera;
                #   * the phase reference was *coasted* before differencing, so `omega_meas` was an
                #     innovation (omega_true - omega_hat) and the 0.5 blend then converged to half the
                #     true rate (measured |omega| = 6.8 at a true 10 rad/s and 9.4 at 20).
                # Differencing the *frame-time* phase over the frame interval (what the MuJoCo harness
                # does with `track["phase"]`) fixes both.  The lead is still re-evaluated every control
                # tick from the coasted phase, so twin and harness remain comparable tick for tick.
                if not hasattr(self, "trk_frame_phase"):
                    self.trk_frame_phase = torch.zeros(self.num_envs, device=self.device)
                dt_frame = (self.t - self.trk_frame_t).clamp_min(1e-3)
                dphase = torch.remainder(phase - self.trk_frame_phase + math.pi, 2.0 * math.pi) - math.pi
                omega_meas = dphase / dt_frame
                blended = 0.5 * self.trk_omega + 0.5 * omega_meas
                seeded = torch.where(self.trk_init, blended, torch.zeros_like(omega_meas))
                self.trk_omega = torch.where(fresh, seeded, self.trk_omega)
                self.trk_frame_phase = torch.where(fresh, phase, self.trk_frame_phase)
                self.trk_centre = torch.where(fresh[:, None], centre, self.trk_centre)
                self.trk_init = self.trk_init | fresh
                self.trk_frame_t = torch.where(fresh, self.t, self.trk_frame_t)
                anchor = self.meas_capture_t if cfg.ring_track_capture_t else self.t
                self.trk_anchor_t = torch.where(fresh, anchor, self.trk_anchor_t)
                now_phase = self.trk_frame_phase + self.trk_omega * (self.t - self.trk_anchor_t)
                future = now_phase + self.trk_omega * flight[:, 0]
                ahead = torch.cat((self.trk_centre[:, :2] + radius * torch.stack(
                    (torch.cos(future), torch.sin(future)), dim=-1), self.trk_centre[:, 2:3]), dim=-1)
                return torch.where(self.trk_init[:, None], ahead - self.meas[:, :3],
                                   torch.zeros_like(self.meas[:, :3]))
            # -- the pre-2026-09-25 form, kept so the artefacts scored with it stay reproducible
            #    (`ring_track_frame_dt=False`); its two defects are documented above --
            dt_frame = (self.t - self.trk_t).clamp_min(1e-3)
            dphase = torch.remainder(phase - self.trk_phase + math.pi, 2.0 * math.pi) - math.pi
            omega_meas = dphase / dt_frame
            # Seed the rate at zero on the first *fresh* frame.  The old form took dphase/dt_frame at
            # face value there, and dt_frame is the 1 ms clamp on the very first tick, so the tracker
            # started at ~1e3 rad/s and needed about 24 ticks of EMA to wash it out -- i.e. the first
            # 0.24 s of every episode ran on a base lead that was metres wrong (measured 2026-09-25,
            # max 4.18 m at 10 rad/s; scripts/probe_lead_parity.py).  Deployment already starts at zero,
            # so this is what makes train and deploy the same tracker.
            # this form re-blends on every control tick, which mixed a stale phase difference into the
            # rate and made it overshoot and flip sign between frames (the sawtooth in
            # docs/RING_TRACK_RATE_20260925.md)
            seeded = self.trk_init | fresh
            correction = torch.where(self.trk_init, 0.5 * self.trk_omega + 0.5 * omega_meas,
                                     torch.zeros_like(omega_meas))
            self.trk_omega = torch.where(seeded, correction, self.trk_omega)
            self.trk_phase = torch.where(fresh, phase, self.trk_phase)
            self.trk_centre = torch.where(fresh[:, None], centre, self.trk_centre)
            self.trk_init = self.trk_init | fresh
            self.trk_t = torch.where(fresh, self.t, self.trk_t)
            # coast: advance the phase to *now*, then to the impact time
            self.trk_phase = self.trk_phase + self.trk_omega * (self.t - self.trk_t)
            self.trk_t = self.t.clone()
            future = self.trk_phase + self.trk_omega * flight[:, 0]
            ahead = torch.cat((self.trk_centre[:, :2] + radius * torch.stack(
                (torch.cos(future), torch.sin(future)), dim=-1), self.trk_centre[:, 2:3]), dim=-1)
            return torch.where(self.trk_init[:, None], ahead - self.meas[:, :3],
                               torch.zeros_like(self.meas[:, :3]))
        if cfg.base_lead != "ring":
            raise ValueError(f"unknown base_lead {cfg.base_lead!r}")
        radius = cfg.ring_radius_m
        yaw = self.meas[:, 3]
        normal = torch.stack((torch.cos(yaw), torch.sin(yaw), torch.zeros_like(yaw)), dim=-1)
        centre = self.meas[:, :3] - radius * normal
        centre = torch.cat((centre[:, :2], self.meas[:, 2:3]), dim=-1)
        phase_now = torch.atan2(self.meas[:, 1] - centre[:, 1], self.meas[:, 0] - centre[:, 0])
        dt_prev = (self.t - self.meas_prev_t).clamp_min(1e-3)
        phase_prev = torch.atan2(self.meas_prev[:, 1] - centre[:, 1],
                                 self.meas_prev[:, 0] - centre[:, 0])
        dphase = torch.remainder(phase_now - phase_prev + math.pi, 2.0 * math.pi) - math.pi
        omega = torch.where(self.meas_has_prev, dphase / dt_prev, torch.zeros_like(dphase))
        future = phase_now + omega * flight[:, 0]
        ahead = torch.cat((centre[:, :2] + radius * torch.stack(
            (torch.cos(future), torch.sin(future)), dim=-1), self.meas[:, 2:3]), dim=-1)
        return torch.where(self.meas_has_prev[:, None], ahead - self.meas[:, :3],
                           torch.zeros_like(self.meas[:, :3]))

    def _apply_static_gate(self, delta: torch.Tensor) -> torch.Tensor:
        """The bridge's static-regime rule, on the twin's own measurement channel (goal §22/§24).

        ``deployment/pnp_bridge.py`` drops the learned correction -- and only the correction, never the
        trigger -- while the *estimated* ring rate has stayed below ``static_gate_omega`` for
        ``static_gate_dwell_s``.  The twin did not model the rule, so a policy whose correction is harmful at
        low spin (the "Static" pathology) was scored here as if that correction reached the gimbal.  The
        estimate is the plate-id channel, which the twin has always carried (``meas_plate_index``); before
        the window fills, the rate falls back to the coasting tracker, as the bridge falls back to
        ``_lead_state["omega"]`` before its estimator reports ready.

        Returns the correction the gimbal actually receives.  The caller keeps the *requested* delta for the
        correction penalties: the policy is charged for what it asks for, and the gate describes the world it
        acts in rather than being a licence to emit corrections for free.

        The gate keeps its *own* clock and never resets: the robot's estimator is one sliding window over a
        continuous stream, while the twin's ``self.t`` restarts at every episode.  Sharing ``self.t`` would
        mix a fresh episode's times with the previous episode's samples and turn the fit into noise (and it
        would re-close the gate for 0.2 s on every reset of a *spinning* target, which the robot never does).
        """

        cfg = self.cfg
        if not hasattr(self, "gate_closed"):
            self.gate_t = torch.zeros(self.num_envs, device=self.device)
            self.gate_low_since = torch.full((self.num_envs,), -1.0, device=self.device)
            self.gate_closed = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
            self.gate_closed_steps = torch.zeros(self.num_envs, device=self.device)
            if cfg.static_gate_estimator == "id":
                self.gate_est = BatchedIdPhaseEstimator(num_envs=self.num_envs, device=self.device)
        self.gate_t = self.gate_t + cfg.dt
        now = self.gate_t
        tracker_rate = getattr(self, "trk_omega", None)
        if tracker_rate is None:                      # base_lead == "ring": no coasting tracker state
            tracker_rate = torch.zeros(self.num_envs, device=self.device)
        if cfg.static_gate_estimator == "id":
            # only a *fresh* frame carries a phase; `meas` keeps the last one and its plate index with it
            self.gate_est.update(now, self.meas[:, 3], self.meas_plate_index, mask=self.meas_valid)
            gate_rate = torch.where(self.gate_est.ready, self.gate_est.rate, tracker_rate)
        else:
            gate_rate = tracker_rate
        low = gate_rate.abs() < float(cfg.static_gate_omega)
        if cfg.static_gate_dwell_s > 0.0:
            # the dwell is what keeps the gate open through a spin *reversal*, where the true rate really
            # does cross zero for an instant (20 rad/s: 0.458 -> 0.409 without it, STATIC_GATE_20260926.md)
            never = torch.full_like(self.gate_low_since, -1.0)
            self.gate_low_since = torch.where(low & (self.gate_low_since < 0.0), now,
                                              torch.where(low, self.gate_low_since, never))
            low_for = torch.where(self.gate_low_since >= 0.0, now - self.gate_low_since,
                                  torch.zeros_like(now))
            closed = low_for >= float(cfg.static_gate_dwell_s) - 1e-12
        else:
            closed = low
        self.gate_closed = closed
        self.gate_closed_steps = self.gate_closed_steps + closed.float()
        return torch.where(closed[:, None], torch.zeros_like(delta), delta)

    def _spawn_pending(self, trigger: torch.Tensor) -> torch.Tensor:
        """Arm a shot: the muzzle state is captured now, the ball leaves after ``fire_delay``."""

        free = ~self.proj_alive
        spawn = trigger & free.any(dim=1)
        self.fire_pending = torch.where(spawn, self.fire_delay, self.fire_pending)
        bore = torch.stack((torch.cos(self.pitch) * torch.cos(self.yaw),
                            torch.cos(self.pitch) * torch.sin(self.yaw),
                            torch.sin(self.pitch)), dim=-1)
        self.pending_origin = torch.where(spawn[:, None], self._muzzle(), self.pending_origin)
        if self.cfg.dr_extra:
            # muzzle dispersion (goal 12): rotate the shot direction by a small random angle in the
            # plane perpendicular to the bore, sigma from the configured 0-3 mrad per env
            axis_perp = torch.cross(bore, torch.tensor([0.0, 0.0, 1.0], device=self.device)
                                    .expand_as(bore), dim=-1)
            axis_perp = axis_perp / axis_perp.norm(dim=-1, keepdim=True).clamp_min(1e-6)
            angle = self.dispersion_rad * self._randn(self.num_envs)
            cos_a, sin_a = torch.cos(angle)[:, None], torch.sin(angle)[:, None]
            cross = torch.cross(axis_perp, bore, dim=-1)
            bore = bore * cos_a + cross * sin_a
            bore = bore / bore.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        self.pending_dir = torch.where(spawn[:, None], bore, self.pending_dir)
        self.shots = self.shots + spawn.float()
        return spawn

    def _release_pending(self, dt: float) -> None:
        self.fire_pending = (self.fire_pending - dt).clamp_min(0.0)
        release = (self.fire_pending <= 0.0) & (self.pending_dir.norm(dim=-1) > 0.0)
        if not bool(release.any()):
            return
        rows = torch.arange(self.num_envs, device=self.device)
        slot = (~self.proj_alive).float().argmax(dim=1)
        self.proj_pos[rows, slot] = torch.where(release[:, None], self.pending_origin,
                                                self.proj_pos[rows, slot])
        self.proj_vel[rows, slot] = torch.where(
            release[:, None], self.pending_dir * self.bullet_speed[:, None],
            self.proj_vel[rows, slot])
        self.proj_age[rows, slot] = torch.where(release, torch.zeros_like(self.proj_age[rows, slot]),
                                                self.proj_age[rows, slot])
        self.proj_alive[rows, slot] = self.proj_alive[rows, slot] | release
        self.pending_dir = torch.where(release[:, None], torch.zeros_like(self.pending_dir),
                                       self.pending_dir)

    def _hit_test(self, plates: torch.Tensor, normals: torch.Tensor):
        """Swept segment vs plate rectangle -- the *training-side* projectile (goal §15)."""

        dt = self.cfg.dt
        end = self.proj_pos
        delta = self.proj_vel * dt
        start = end - delta
        seg = delta[:, :, None, :]
        nrm = normals[:, None, :, :]
        denom = (seg * nrm).sum(-1)
        num = ((plates[:, None, :, :] - start[:, :, None, :]) * nrm).sum(-1)
        safe = torch.where(denom.abs() < 1e-9, torch.full_like(denom, 1e-9), denom)
        tpar = num / safe
        valid = ((denom.abs() >= 1e-9) & (tpar >= 0.0) & (tpar <= 1.0)
                 & self.proj_alive[:, :, None])
        point = start[:, :, None, :] + seg * tpar[..., None]
        rel = point - plates[:, None, :, :]
        up = torch.zeros_like(rel)
        up[..., 2] = 1.0
        tangent = torch.cross(up, nrm, dim=-1)
        tangent = tangent / tangent.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        inside = (((rel * tangent).sum(-1).abs() <= 0.135 / 2 + 0.0085)
                  & ((rel * up).sum(-1).abs() <= 0.125 / 2 + 0.0085))
        hit = valid & inside
        centre = (((rel * tangent).sum(-1).abs() <= 0.135 / 4.0)
                  & ((rel * up).sum(-1).abs() <= 0.125 / 4.0))
        return hit.any(-1), (valid & inside & centre).any(-1)

    # -- main loop ---------------------------------------------------------------------------
    def step(self, actions):
        cfg = self.cfg
        dt = cfg.dt
        a = torch.as_tensor(actions, device=self.device, dtype=torch.float32)
        if a.dim() == 1:
            a = a.unsqueeze(0)
        delta = a[:, :3].clamp(-cfg.max_hit_correction_m, cfg.max_hit_correction_m)
        fire_req = a[:, 3] > 0.0
        self.t = self.t + dt
        self.step_count = self.step_count + 1
        self.fire_timer = (self.fire_timer - dt).clamp_min(0.0)
        # the armour ring keeps spinning (with occasional reversals, as the real target does)
        flip = self._rand(self.num_envs) < cfg.spin_flip_per_s * dt
        self.spin_dir = torch.where(flip, -self.spin_dir, self.spin_dir)
        if cfg.spin_accel_max > 0.0:
            # ramp the ring's spin during the episode (goal 9/12)
            self.spin = (self.spin + self.spin_accel * dt).clamp(0.0, 30.0)
        elif cfg.spin_sine_amp_rad_s > 0.0 and cfg.spin_sine_hz > 0.0:
            # sinusoidal spin about the stage's nominal rate; negative values are allowed on purpose, so
            # the ring genuinely reverses (the effective rate it uses everywhere is spin * spin_dir)
            omega = 2.0 * math.pi * float(cfg.spin_sine_hz)
            self.spin = self.spin_base + float(cfg.spin_sine_amp_rad_s) * torch.sin(omega * self.t)
        if cfg.target_motion != "static":
            mode = cfg.target_motion
            if mode == "cv":
                pass                                    # constant velocity, only the box below
            elif mode == "constant_accel":
                self.target_vel = self.target_vel + self.target_accel * dt
                spd = self.target_vel.norm(dim=-1, keepdim=True).clamp_min(1e-6)
                cap = cfg.target_speed_mps[1]
                self.target_vel = torch.where(spd > cap, self.target_vel / spd * cap, self.target_vel)
            elif mode == "s_curve":
                # lateral sinusoid: v_y = A * omega * cos(omega t), v_x kept small
                amp = cfg.target_box_m[0] * 0.5
                vy = amp * self.motion_omega * torch.cos(self.motion_omega * self.t)
                self.target_vel[:, 1] = vy
                self.target_vel[:, 0] = 0.5 * torch.sign(self.target_vel[:, 0]) * torch.abs(vy)
            elif mode == "stop_and_go":
                moving = torch.remainder(self.t * self.motion_omega, 2.0 * math.pi) < (
                    self.motion_duty * 2.0 * math.pi)
                self.target_vel = torch.where(moving[:, None], self.target_vel,
                                              torch.zeros_like(self.target_vel))
            elif mode == "random_accel":
                self.target_accel = 0.5 * self.target_accel + 2.0 * self._randn(self.num_envs, 3)
                self.target_vel = self.target_vel + self.target_accel * dt
                self.target_vel[:, 2] = 0.0
                speed = self.target_vel.norm(dim=-1, keepdim=True).clamp_min(1e-6)
                cap = cfg.target_speed_mps[1]
                self.target_vel = torch.where(speed > cap, self.target_vel / speed * cap,
                                              self.target_vel)
            else:
                raise ValueError(f"unknown target_motion {mode!r}")
            self.centre = self.centre + self.target_vel * dt
            # keep the target inside the arena: reflect the velocity component that left the box
            lat, dep = cfg.target_box_m
            x_lo = (self.range_centre - dep).clamp_min(0.5)
            x_hi = self.range_centre + dep
            flip_y = (self.centre[:, 1].abs() > lat) & (
                self.centre[:, 1] * self.target_vel[:, 1] > 0.0)
            self.target_vel[:, 1] = torch.where(flip_y, -self.target_vel[:, 1],
                                                self.target_vel[:, 1])
            flip_x = ((self.centre[:, 0] < x_lo) & (self.target_vel[:, 0] < 0.0)) | (
                (self.centre[:, 0] > x_hi) & (self.target_vel[:, 0] > 0.0))
            self.target_vel[:, 0] = torch.where(flip_x, -self.target_vel[:, 0],
                                                self.target_vel[:, 0])
            self.centre[:, 1] = self.centre[:, 1].clamp(-lat - 0.5, lat + 0.5)
            self.centre[:, 0] = torch.max(torch.min(self.centre[:, 0], x_hi + 0.5), x_lo - 0.5)
        self.phase = self.phase + self.spin * self.spin_dir * dt
        plates, normals = self._plates()
        frame = torch.cat((plates.reshape(self.num_envs, -1), normals.reshape(self.num_envs, -1)),
                          dim=-1)
        self.sensor_history.append(frame)
        if len(self.sensor_history) > self.max_history:
            self.sensor_history.pop(0)
        depth = len(self.sensor_history)
        late = self.latency_steps.clamp_max(depth - 1)
        pick = (depth - 1) - late
        chosen = torch.stack(self.sensor_history, dim=0)[pick,
                                                         torch.arange(self.num_envs,
                                                                      device=self.device)]
        delayed_plates = chosen[:, :12].reshape(self.num_envs, N_ARMOR, 3)
        delayed_normals = chosen[:, 12:].reshape(self.num_envs, N_ARMOR, 3)
        self.frame_countdown = self.frame_countdown - 1
        due = self.frame_countdown <= 0
        self.frame_countdown = torch.where(due, self.frame_period, self.frame_countdown)
        self._sample_measurement(delayed_plates, delayed_normals, late, due)

        muzzle = self._muzzle()
        # analytic lead (CV or ring model) that the policy corrects on top (goal §4)
        flight = ((self.meas[:, :3] - muzzle).norm(dim=-1, keepdim=True)
                  / self.bullet_speed[:, None])
        lead = self._base_lead(flight)
        # The deployment regime rule the robot actually runs (`configs/deployment.yaml` -> `regime`).  Off
        # by default: with `static_gate_omega = None` nothing below allocates state or touches the tensors.
        gate_on = cfg.static_gate_omega is not None and cfg.base_lead in ("ring", "ring_track")
        delta_applied = self._apply_static_gate(delta) if gate_on else delta
        self.delta_applied = delta_applied        # what the gimbal gets; the request stays in `delta`
        fresh_valid = self.meas_valid & due
        self.meas_prev = torch.where(fresh_valid[:, None], self.meas[:, :3], self.meas_prev)
        self.meas_prev_t = torch.where(fresh_valid, self.t, self.meas_prev_t)
        self.meas_has_prev = self.meas_has_prev | fresh_valid
        d = (self.meas[:, :3] + lead + delta_applied) - muzzle
        # A missing frame leaves ``meas`` at its reset value (0,0,0) and ``meas_valid`` False -- for a
        # target inside the armor ring no plate is visible at all.  Aiming at the origin sent the
        # reference ~46 deg down, pinned the pitch at its lower limit and charged the joint-limit
        # penalty every step (measured: point-blank 0.4-0.5 m, episode reward -38.7, 0.1 shots).  Coast
        # on the last commanded direction instead; the policy still sees target_valid=0 and a growing
        # measurement_age, so "no target" stays observable (goal 26/34).
        valid_now = self.meas_valid[:, None]
        # PnP dropout recovery time (goal 18): measure how long a drop lasts before a valid frame
        # returns.  The first ever frame is not a recovery, hence `waiting_first_frame`.
        just_valid = self.meas_valid
        self.valid_frames = self.valid_frames + self.meas_valid.float()
        if bool(just_valid.any()):
            first = just_valid & self.waiting_first_frame
            recovered = just_valid & (~self.waiting_first_frame) & (self.t - self.last_valid_t > 1e-9)
            gap = (self.t - self.last_valid_t)
            self.recovery_sum = self.recovery_sum + torch.where(recovered, gap,
                                                                torch.zeros_like(gap))
            self.recovery_count = self.recovery_count + recovered.float()
            self.waiting_first_frame = torch.where(first, torch.zeros_like(self.waiting_first_frame),
                                                   self.waiting_first_frame)
            self.last_valid_t = torch.where(just_valid, self.t, self.last_valid_t)
        # keep the whole vector (direction *and* range): the ballistic solution depends on the range,
        # so re-normalising to a fixed distance would aim as if the target were at that distance --
        # measured while developing this: normalising to 5 m dropped the 8-12 m hit rate to 0.002
        self.aim_dir_last = torch.where(valid_now, d, self.aim_dir_last)
        d = torch.where(valid_now, d, self.aim_dir_last)
        rho = d[:, :2].norm(dim=-1).clamp_min(1e-3)
        dz = d[:, 2]
        yaw_ref = torch.atan2(d[:, 1], d[:, 0])
        pitch_ref, reachable = ballistic_reference(rho, dz, self.bullet_speed, gravity=9.81)
        if cfg.ballistic_envelope:
            # the solver's own limits: horizontal range and the pitch it is willing to solve for
            inside = ((rho >= 0.30) & (rho <= 20.0) & (pitch_ref.abs() <= 1.20))
            if not hasattr(self, "env_aim"):
                # goal §24's fallback wording: with no previous in-envelope reference, hold where the
                # gimbal already is rather than latching the first (refused) solution
                self.env_aim = torch.stack((self.yaw, self.pitch), dim=-1)
            held = torch.where(inside[:, None], torch.stack((yaw_ref, pitch_ref), dim=-1), self.env_aim)
            self.env_aim = held
            yaw_ref, pitch_ref = held[:, 0], held[:, 1]
            self.envelope_blocked = ~inside
        yaw_ref, pitch_ref = self._command_path(yaw_ref, pitch_ref)
        self._close_loop(yaw_ref, pitch_ref, dt)
        # goal 18 asks for yaw and pitch tracking error separately.  tracking_error_deg below is the
        # magnitude of the bore-to-reference angle, which cannot say WHICH axis is lagging -- and on the
        # robot the two axes have different budgets (a 1.7 deg elevation bias was what the plant-shape
        # collapse actually looked like, while azimuth was untouched).
        self.yaw_track_error_deg = torch.rad2deg(torch.atan2(
            torch.sin(yaw_ref - self.yaw), torch.cos(yaw_ref - self.yaw)))
        self.pitch_track_error_deg = torch.rad2deg(pitch_ref - self.pitch)
        saturated = ((self.yaw_rate.abs() >= self.rate_max - 1e-6)
                     | (self.pitch_rate.abs() >= self.rate_max - 1e-6))
        self.saturated = self.saturated + saturated.float()
        lo, hi = self.robot["gimbal"]["pitch"]["travel_limit_rad"]
        over = (self.pitch < lo) | (self.pitch > hi)
        if cfg.joint_limit_mode == "event":
            # charge once per crossing into the limit, not on every step spent there
            over_prev = getattr(self, "_over_prev", torch.zeros_like(over))
            charge = over & (~over_prev)
            self._over_prev = over.clone()
        else:
            charge = over
        self.joint_limit_events = self.joint_limit_events + charge.float()
        self.pitch = self.pitch.clamp(lo, hi)

        aim_vec = self.meas[:, :3] - muzzle
        bore = torch.stack((torch.cos(self.pitch) * torch.cos(self.yaw),
                            torch.cos(self.pitch) * torch.sin(self.yaw),
                            torch.sin(self.pitch)), dim=-1)
        self.aim_error_deg = torch.rad2deg(torch.acos(
            (bore * aim_vec / aim_vec.norm(dim=-1, keepdim=True).clamp_min(1e-6)).sum(-1)
            .clamp(-1.0, 1.0)))
        track_dir = torch.stack((torch.cos(yaw_ref) * torch.cos(pitch_ref),
                                 torch.sin(yaw_ref) * torch.cos(pitch_ref),
                                 torch.sin(pitch_ref)), dim=-1)
        self.tracking_error_deg = torch.rad2deg(torch.acos(
            (bore * track_dir).sum(-1).clamp(-1.0, 1.0)))

        # dense impact-point-quality term (goal 14) -- where would a shot fired along the commanded
        # direction actually pass the target plane?
        self.aim_quality = torch.zeros(self.num_envs, device=self.device)
        if cfg.aim_quality_weight > 0.0:
            muzzle_now = self._muzzle()
            vel = track_dir * self.bullet_speed[:, None]
            rel = plates - muzzle_now[:, None, :]
            denom = (vel[:, None, :] * normals).sum(-1)
            t_star = (rel * normals).sum(-1) / torch.where(denom.abs() < 1e-6,
                                                           torch.full_like(denom, 1e-6), denom)
            ok = (denom > 1e-6) & (t_star > 0.0)
            impact = muzzle_now[:, None, :] + vel[:, None, :] * t_star[..., None]
            impact = impact.clone()
            impact[..., 2] = impact[..., 2] - 0.5 * 9.81 * t_star ** 2
            dist = (impact - plates).norm(dim=-1)
            dist = torch.where(ok, dist, torch.full_like(dist, 1e3)).min(dim=-1).values
            self.aim_quality = (1.0 - (dist / cfg.aim_quality_tol_m).clamp(0.0, 1.0))

        gate = torch.ones(self.num_envs, dtype=torch.bool, device=self.device)
        if cfg.fire_gate_enabled:
            gate = self.tracking_error_deg <= cfg.fire_gate_tol_deg
        if cfg.ballistic_envelope:
            blocked = getattr(self, "envelope_blocked", None)
            if blocked is not None:
                gate = gate & (~blocked)
        fire_ok = fire_req & (self.fire_timer <= 0.0) & self.meas_valid & gate
        self.fire_while_invalid = self.fire_while_invalid + (fire_req & (~self.meas_valid)).float()
        spawned = self._spawn_pending(fire_ok)
        self.fire_timer = torch.where(spawned, torch.full_like(self.fire_timer, 0.1),
                                      self.fire_timer)
        self._release_pending(dt)

        was_alive = self.proj_alive.clone()
        self.proj_pos = self.proj_pos + self.proj_vel * dt
        self.proj_vel = self.proj_vel.clone()
        self.proj_vel[..., 2] = self.proj_vel[..., 2] - 9.81 * dt
        self.proj_age = self.proj_age + dt
        hit, centre_hit = self._hit_test(plates, normals)
        missed = (~hit) & was_alive & ((self.proj_age > 3.0) | (self.proj_pos[..., 2] < 0.0))
        self.proj_alive = was_alive & (~hit) & (~missed)
        self.hits = self.hits + hit.float().sum(-1)
        self.center_hits = self.center_hits + centre_hit.float().sum(-1)
        self.misses = self.misses + missed.float().sum(-1)

        # goal 18/35: keep every term separate so a run can be attributed without re-running it
        terms = {
            "rc_hit": cfg.hit_reward * hit.float().sum(-1),
            "rc_center": cfg.center_hit_reward * centre_hit.float().sum(-1),
            "rc_miss": cfg.miss_penalty * missed.float().sum(-1),
            "rc_valid_fire": cfg.valid_fire_reward * spawned.float(),
            "rc_ammo": cfg.ammo_penalty * spawned.float(),
            "rc_aim_quality": cfg.aim_quality_weight * self.aim_quality,
            "rc_correction": -cfg.correction_penalty * (delta ** 2).sum(-1),
            "rc_static_correction": -cfg.static_correction_penalty * (delta ** 2).sum(-1)
            * (self.spin.abs() < cfg.static_spin_max_rad_s).float(),
            "rc_saturation": cfg.saturation_penalty * saturated.float(),
            "rc_joint_limit": cfg.joint_limit_penalty * charge.float(),
            "rc_jerk": cfg.jerk_penalty * (delta_applied - self.prev_action[:, :3]).norm(dim=-1),
            "rc_impact_shaping": cfg.impact_shaping * torch.where(
                self.meas_valid, -self.tracking_error_deg / 90.0,
                torch.zeros_like(self.tracking_error_deg)),
            "rc_misaligned_fire": cfg.fire_when_misaligned_penalty * (
                spawned & (self.tracking_error_deg
                           > cfg.misaligned_fire_threshold_deg)).float(),
        }
        reward = torch.zeros(self.num_envs, device=self.device)
        for name, value in terms.items():
            reward = reward + value
            getattr(self, name).add_(value * cfg.reward_scale)
        first = hit.any(-1) & torch.isnan(self.first_hit_time)
        self.first_hit_time = torch.where(first, self.t, self.first_hit_time)
        reward = reward * cfg.reward_scale
        self.ep_reward = self.ep_reward + reward
        # The bridge builds its `previous_action` from the *post-gate* delta, so the gate has to be visible
        # on that channel too; ungated, this is still exactly `a`.
        self.prev_action = torch.cat((delta_applied, a[:, 3:4]), dim=-1) if gate_on else a
        obs = self._obs()
        critic_obs = self._critic_obs(obs)
        terminated = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        truncated = self.step_count >= cfg.episode_steps
        info = self._info()
        if bool(truncated.any()):
            self.reset(torch.nonzero(truncated, as_tuple=False).flatten())
            obs = self._obs()
            critic_obs = self._critic_obs(obs)
        return (obs.cpu().numpy(), critic_obs.cpu().numpy(), reward.cpu().numpy(),
                terminated.cpu().numpy(), truncated.cpu().numpy(), info)

    def _info(self) -> dict:
        """Every goal 18 metric, gathered with ONE device->host transfer.

        Each ``float(tensor)`` is a separate synchronisation and this runs once per environment step.
        Measured on CUDA at 256 environments: 32 conversions cost about 1.8 ms of a 10.5 ms step, and
        the step is launch-bound (only 11 % of its wall time is CUDA kernel time), so asking the device
        once instead of 32 times is a direct throughput win.  It cannot change a value -- the same
        tensors are reduced, only the number of transfers differs.
        """

        shots = self.shots.clamp_min(1e-6)
        hits_mean = self.hits.mean()
        valid = ~torch.isnan(self.first_hit_time)
        reward_names = ("rc_hit", "rc_center", "rc_miss", "rc_valid_fire", "rc_ammo", "rc_saturation",
                        "rc_joint_limit", "rc_jerk", "rc_impact_shaping", "rc_aim_quality",
                        "rc_correction", "rc_static_correction", "rc_misaligned_fire")
        scalars = [
            ("hit_rate", (self.hits / shots).mean()),
            ("hits", hits_mean),
            ("shots", self.shots.mean()),
            ("misses", self.misses.mean()),
            ("center_hit_rate", (self.center_hits / shots).mean()),
            ("aim_error_deg", self.aim_error_deg.mean()),
            ("tracking_error_deg", self.tracking_error_deg.mean()),
            ("yaw_tracking_error_deg", self.yaw_track_error_deg.abs().mean()),
            ("pitch_tracking_error_deg", self.pitch_track_error_deg.abs().mean()),
            ("miss_rate", (self.misses / shots).mean()),
            # goal §24's ballistic envelope: the share of steps whose geometry the robot's solver refuses
            ("out_of_envelope_steps",
             (getattr(self, "envelope_blocked",
                      torch.zeros(self.num_envs, device=self.device)).float().mean()
              if self.cfg.ballistic_envelope else torch.zeros((), device=self.device))),
            # how much of the episode the deployment regime rule was shut for (0.0 when it is not modelled)
            ("gate_closed_rate",
             (getattr(self, "gate_closed_steps", torch.zeros((), device=self.device))
              / self.step_count.clamp_min(1).float()).mean()),
            ("joint_limit_events", self.joint_limit_events.mean()),
            ("fire_while_invalid", self.fire_while_invalid.mean()),
            ("mean_episode_reward", self.ep_reward.mean()),
            # goal 18: time to first hit.  An empty selection means no episode ever hit, and the mean
            # of an empty tensor is already nan -- so no branch (and no extra sync) is needed.
            ("time_to_first_hit_s", self.first_hit_time[valid].mean()),
            ("first_hit_fraction", valid.float().mean()),
            # ratio of population means: envs that never hit would send a per-env ratio to infinity
            ("shots_per_hit", self.shots.mean() / hits_mean.clamp_min(1e-6)),
            ("damage_per_second", hits_mean / max(float(self.cfg.episode_seconds), 1e-6)),
            ("saturation_rate",
             (self.saturated / self.step_count.clamp_min(1).float()).mean()),
            ("dropout_recovery_s",
             (self.recovery_sum / self.recovery_count.clamp_min(1e-6)).mean()),
            ("measurement_valid_rate",
             (self.valid_frames / self.step_count.clamp_min(1).float()).mean()),
        ]
        scalars += [(f"reward_{name[3:]}", getattr(self, name).mean()) for name in reward_names]
        values = torch.stack([value.reshape(()) for _, value in scalars]).tolist()
        return {name: float(value) for (name, _), value in zip(scalars, values)}
