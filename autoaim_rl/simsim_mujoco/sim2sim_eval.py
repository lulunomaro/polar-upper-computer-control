"""MuJoCo Sim2Sim evaluation of the frozen policy (project goal §20-§22).

    python simsim_mujoco/sim2sim_eval.py --policy onnx --onnx exports/actor.onnx
    python simsim_mujoco/sim2sim_eval.py --policy baseline

Shared with Isaac and with the robot: the observation builder, the ballistic solver, the PID and
the scenario definition.  Not shared: the physics engine (that is the whole point) and the
projectile used for scoring -- MuJoCo runs are scored by ``evaluation/projectile.py`` (RK4), which
is a different implementation from the training-side integrator (goal §15).
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import sys
from pathlib import Path

import numpy as np

THIS = Path(__file__).resolve()
ROOT = THIS.parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from ballistic.solver import BallisticSolver                                  # noqa: E402
from common.config import load_config                                         # noqa: E402
from common.interfaces import GimbalObservation, PnPObservation, ShooterObservation  # noqa: E402
from common.observations.builder import ObservationBuilder                    # noqa: E402
from common.estimators import IdPhaseEstimator, RotationRateEstimator             # noqa: E402
from control.pid import GimbalPid                                             # noqa: E402
from evaluation.projectile import simulate_shot                               # noqa: E402
from gimbal_lab.assets.gimbal_asset import ChainTargetRing                    # noqa: E402
from perception.virtual_pnp import CameraIntrinsics, VirtualPnPConfig, VirtualPnPSensor  # noqa: E402
from simsim_mujoco.gimbal_model import MuJoCoGimbal                           # noqa: E402


class OnnxPolicy:
    """The exported actor: ``(obs, hidden) -> (aim mean, fire logit, hidden)``."""

    def __init__(self, path: str | Path) -> None:
        import onnxruntime as ort

        # Single-threaded on purpose.  The exported actor's fire logit sits close enough to zero that
        # onnxruntime's intra-op reduction order decides whether a shot happens, so the same row with
        # the same seed read 0.091 in one process and 0.000 in another (measured 2026-09-23, the
        # 'PnP dropout 10%' row) -- the §22 table has to be reproducible before it can be quoted.
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(path), sess_options=options,
                                            providers=["CPUExecutionProvider"])
        meta = Path(str(path)).with_suffix(".json")
        payload = json.loads(meta.read_text(encoding="utf8")) if meta.exists() else {}
        self.hidden_size = int(payload.get("hidden_size", 128))
        self.max_correction = 0.5
        self.hidden = np.zeros((1, 1, self.hidden_size), np.float32)

    def reset(self) -> None:
        self.hidden = np.zeros_like(self.hidden)

    def __call__(self, obs: np.ndarray, valid: bool) -> tuple[np.ndarray, bool]:
        mean, logit, self.hidden = self.session.run(
            None, {"obs": obs.reshape(1, -1).astype(np.float32), "hidden_in": self.hidden})
        delta = np.clip(mean[0], -self.max_correction, self.max_correction)
        return delta, bool(logit[0] > 0.0 and valid)


class BaselinePolicy:
    """Δ=0 (aim straight at the measured plate) and fire whenever the target is visible."""

    def reset(self) -> None:
        return None

    def __call__(self, obs: np.ndarray, valid: bool) -> tuple[np.ndarray, bool]:
        return np.zeros(3), bool(valid)


class ForceFirePolicy:
    """Ablation wrapper: keep the learned aim, replace the learned trigger with "always request".

    The deployment gate (bore within 3 deg of the commanded aim) and the 0.1 s cooldown still
    apply, so this measures the *aim* channel on its own -- the comparison the sim2sim report needs
    to separate "the trigger did not transfer" from "the aim did not transfer" (goal 21).
    """

    def __init__(self, inner) -> None:
        self.inner = inner

    def reset(self) -> None:
        self.inner.reset()

    def __call__(self, obs: np.ndarray, valid: bool) -> tuple[np.ndarray, bool]:
        delta, _ = self.inner(obs, valid)
        return delta, bool(valid)


def aggregate(runs: list[dict]) -> dict:
    """Mean and spread of one scenario over several seeds (same shape as a single run).

    ``hit_rate`` is pooled (total hits / total shots) rather than a mean of ratios, so a seed that
    happened to fire twice as often does not get the same weight as the others.
    """
    hits = sum(int(r["hits"]) for r in runs)
    shots = sum(int(r["shots"]) for r in runs)
    rates = [float(r["hit_rate"]) for r in runs]
    fire_p95 = [float(r.get("fire_error_deg_p95", float("nan"))) for r in runs]
    first_hits = [float(r.get("first_hit_fraction", float("nan"))) for r in runs]
    misses = [value for run in runs for value in run.get("hit_miss_mm", [])]
    return {
        "spin_rad_s": runs[0]["spin_rad_s"],
        "seconds": runs[0].get("seconds", None),
        "hits": hits,
        "shots": shots,
        "hit_rate": (hits / shots) if shots else 0.0,
        "hit_miss_mm_p50": float(np.percentile(misses, 50)) if misses else None,
        "hit_miss_mm_p90": float(np.percentile(misses, 90)) if misses else None,
        "miss_rate": float(np.nanmean([r.get("miss_rate", float("nan")) for r in runs])),
        "center_hit_rate": float(np.mean([r.get("center_hit_rate", 0.0) for r in runs])),
        "shots_per_hit": (float(np.mean([r["shots_per_hit"] for r in runs if r.get("shots_per_hit")]))
                          if any(r.get("shots_per_hit") for r in runs) else None),
        "time_to_first_hit_s": float(np.nanmean([
            r["time_to_first_hit_s"] if r.get("time_to_first_hit_s") is not None else float("nan")
            for r in runs])) if any(r.get("time_to_first_hit_s") is not None for r in runs) else None,
        "tracking_error_deg": float(np.nanmean([r.get("tracking_error_deg", float("nan"))
                                                for r in runs])),
        "tracking_error_deg_p95": float(np.nanmean([
            r.get("tracking_error_deg_p95", float("nan")) for r in runs])),
        "hit_rate_mean": float(np.mean(rates)),
        "hit_rate_spread": float(max(rates) - min(rates)),
        "mean_aim_error_deg": float(np.mean([r["mean_aim_error_deg"] for r in runs])),
        "fire_error_deg_p95": float(np.nanmean(fire_p95)),
        "first_hit_fraction": float(np.nanmean(first_hits)),
        "frames_seen": int(sum(int(r["frames_seen"]) for r in runs)),
        "frames_dropped": int(sum(int(r["frames_dropped"]) for r in runs)),
        "per_seed": runs,
    }


def _scaled_torque(out: dict, gain: float) -> tuple[float, float]:
    """Command scaling for the goal 12 shape axis; gain 1.0 is the unmodified PID."""
    return (float(out["yaw_torque"]) * gain, float(out["pitch_torque"]) * gain)


def _ring_track_lead(track: dict, t: float, flight: float, position: np.ndarray,
                     ring_radius_m: float) -> np.ndarray:
    """The twin's coasting ring base evaluated at ``t`` -- which may sit *between* camera frames.

    ``ChainVecEnv._base_lead`` advances its tracker phase on every control tick (``trk_phase +=
    trk_omega * (t - trk_t)``) and then predicts to the impact time, so the commanded point keeps moving
    while the measurement is held.  This harness rebuilt the lead only on a new frame and reset it to zero
    otherwise, which aimed the gimbal at the raw plate for two of every three ticks at a 30 Hz camera
    against a 100 Hz loop.  ``track["t"]`` is left at the frame time so the coast can be recomputed
    without mutating the tracker state.
    """

    coast = track["omega"] * max(t - track["t"], 0.0)
    future = track["phase"] + coast + track["omega"] * flight
    ahead = track["centre"].copy()
    ahead[0] = track["centre"][0] + ring_radius_m * math.cos(future)
    ahead[1] = track["centre"][1] + ring_radius_m * math.sin(future)
    return ahead - position


def run_scenario(spin_rad_s: float, policy, seconds: float = 3.0, dt: float = 0.01,
                 seed: int = 0, distance_m: float = 5.0,
                 bullet_speed_mps: float = 25.0, debug: bool = False,
                 camera_hz: float = 30.0, latency_ms: float | None = None,
                 base_lead: str = "cv", ring_radius_m: float = 0.3205,
                 target_velocity_mps: tuple[float, float, float] = (0.0, 0.0, 0.0),
                 spin_accel_rad_s2: float = 0.0, spin_sine_amp_rad_s: float = 0.0,
                 spin_sine_hz: float = 0.0, dropout_p: float | None = None,
                 command_period_s: float = 0.0, cmd_latency_s: float = 0.0,
                 ring_track_capture_t: bool = False,
                 gate_estimator: str = "naive",
                 gate_dwell_s: float = 0.0,
                 max_age_s: float = 0.12, obs_log: list | None = None,
                 stale_hold_s: float | None = None,
                 static_gate_omega: float | None = None,
                 static_gate_omega_truth: float | None = None,
                 loop_damping: float | None = None,
                 elevation_trim_deg: float = 0.0, two_plate: bool = False,
                 # RK4 step for the shot integration.  The plates_fn callable costs one Python call per
                 # step, so 1e-4 runs 4.9x faster than the 2e-5 default; measured 2026-09-25 the two
                 # steps agreed exactly on a static row (50 shots) and differed by one shot in 35 on the
                 # 20 rad/s row.  It also matches the referee's step (scripts/probe_shot_replay.py), so
                 # the harness and the referee now integrate with the same scheme.
                 shot_log: list | None = None, shot_dt: float = 1.0e-4) -> dict:
    # goal 12 "dynamics errors": the twin's shape axis (zeta) changes how fast its closed loop may
    # overshoot, so the independent engine needs the equivalent knob.  A purely proportional
    # controller with more gain integrates further before the error reverses, so scaling the *command*
    # is the same family of change; 1.0 leaves the real two-loop PID untouched.
    # zeta 0.7 is where this engine already sits, so mapping from there keeps the delivered
    # configuration exactly as measured while giving smaller zeta a progressively snappier command.
    loop_gain = (max(1.0, 0.7 / max(float(loop_damping), 1e-3)) if loop_damping is not None
                 else 1.0)
    gimbal = MuJoCoGimbal()
    ring = ChainTargetRing(distance_m=distance_m, spin_rad_s=spin_rad_s,
                           velocity_mps=target_velocity_mps,
                           spin_accel_rad_s2=spin_accel_rad_s2,
                           spin_sine_amp_rad_s=spin_sine_amp_rad_s,
                           spin_sine_hz=spin_sine_hz, two_plate=two_plate,
                           ring_radius_m=ring_radius_m)
    # goal §11/§12's command path: the NUC's control loop was measured at 19-20 Hz and the command crosses
    # ROS -> CAN -> firmware, so the loop runs against the *last command that arrived* (see
    # ChainVecEnv._command_path for the twin side).  0.0 keeps the historical 100 Hz command path.
    command_steps = max(1, int(round(float(command_period_s) / dt))) if float(command_period_s) > 0 else 1
    cmd_latency_steps = max(0, int(round(float(cmd_latency_s) / dt))) if float(cmd_latency_s) > 0 else 0
    cmd_ref: tuple[float, float] | None = None
    cmd_history: list[tuple[float, float]] = []
    sensor_cfg = (VirtualPnPConfig(latency_s=(latency_ms / 1000.0, latency_ms / 1000.0))
                  if latency_ms is not None else VirtualPnPConfig())
    # The twin's default measurement channel loses frames (ChainVecCfg.dropout_p = 0.02, burst 1-4), and the
    # delivered policy was trained with that loss, so a harness that never drops one is a different question.
    # Measured 2026-09-25: matching it costs 0.029 on the Static row and 0.081 on 10 rad/s, i.e. the harness
    # column had been quietly optimistic.  `--dropout_p` still overrides this.
    sensor_cfg = dataclasses.replace(sensor_cfg, dropout_p=0.02, burst_dropout_frames=(1, 4))
    if dropout_p is not None:
        sensor_cfg = dataclasses.replace(sensor_cfg, dropout_p=float(dropout_p))
    sensor = VirtualPnPSensor(camera=CameraIntrinsics(), config=sensor_cfg, seed=seed)
    builder = ObservationBuilder()
    solver = BallisticSolver(muzzle_offset_m=0.0)
    pid = GimbalPid.from_config(load_config("robot"))
    muzzle = np.array([0.0, 0.0, ring.height])
    policy.reset()
    shots = hits = 0
    fire_timer = 0.0
    aim_errors, track_errors = [], []
    # the error *at the moment a shot leaves*, which is what the plates actually see: a mean over all
    # frames hides a loop that is fine on average and ringing exactly when the trigger fires
    fire_errors = []
    hit_miss_mm: list = []          # see the shared metric in ENGINE_DIFFERENCE_20260925.md
    center_hits = 0
    first_hit_t: float | None = None
    # the plate is 13.5 cm x 12.5 cm at ~5 m, i.e. roughly 0.8 deg of angular budget, and the two
    # axes have very different budgets (half-height 6.25 cm vs half-width 6.75 cm) plus gravity acts
    # only on the vertical.  A single total-angle number cannot say which axis is spending the budget.
    fire_az, fire_el = [], []
    # episode-level outcome: this harness runs ONE episode per call, so the question a pooled hit rate
    # cannot answer is simply whether this episode connected at all (twin: first_hit_fraction)
    episode_hit = False
    prev_action = [0.0, 0.0, 0.0, -1.0]
    prev_measurement = None            # for the analytic constant-velocity lead
    prev_measurement_t = 0.0
    prev_seen_ts = None                # capture stamp of the newest frame we have seen
    prev_phase = None                  # for the ring-model lead (the twin's base_lead="ring")
    prev_centre = None
    track: dict = {"phase": None, "omega": 0.0, "centre": None, "t": 0.0, "init": False}
    held_lead = np.zeros(3)            # the two-frame bases only change when a new frame arrives
    # the gate's rotation-rate estimate: robust fit over a short window (common/estimators.py).  The
    # *lead* keeps the environment's own smoothed dphase/dt, because the actor was trained against that
    # exact base -- only the gate, which is a deployment rule, uses the better number.
    # The regime gate's rate estimate.  "naive" is `RotationRateEstimator`, the channel the bridge has run
    # since it was written: measured per frame against the true rate its p50 |error| is 5.1 / 10.1 / 19.9
    # rad/s at 5 / 10 / 20 rad/s (it folds every sample into +-pi of the newest one), so at zero spin it is
    # accurate (0.14 rad/s) and the gate works, while at spin it is noise and the gate fails open.
    # "id" feeds `IdPhaseEstimator` the plate index the detector already reports, which removes the
    # association ambiguity (p50 0.16, p90 <= 2.14 on the same stream:
    # evaluation/reports/rate_channel_options.json).
    if gate_estimator not in ("naive", "id"):
        raise ValueError(f"unknown gate_estimator {gate_estimator!r}")
    rate_est = IdPhaseEstimator() if gate_estimator == "id" else RotationRateEstimator()
    gate_low_since = -1.0          # first time the estimate fell below the gate
    steps = int(round(seconds / dt))
    # Camera cadence.  The training environment only refreshes the measurement (and therefore the
    # analytic CV lead) on a new frame, 24-45 Hz against a 100 Hz control loop.  Feeding the Virtual
    # PnP sensor every control step makes it a 100 Hz camera: identical per-frame noise divided by a
    # 10 ms gap inflates the two-point velocity by ~2-4x.  Measured with the old wiring: even the
    # delta=0 policy scored 0/19 on a stationary target with a 4.7 deg aim error.  Hold the frame.
    frame_period = 1.0 / max(camera_hz, 1e-6)
    last_frame_t = -1e9
    dets: list = []
    # Twin semantics: the training environment never hands the policy a zero-position sample.  When
    # a frame is dropped (or the plate leaves the field of view) it *holds* the last measurement and
    # reports `target_valid = 0` with the age growing until it saturates.  This harness used to feed
    # `PnPObservation(x=y=z=0, target_valid=False)` on every dropped tick and to report a constant
    # `age_s = sensor.latency_s`, so the actor saw an out-of-distribution input on exactly the ticks
    # the dropout test is about: with the same ONNX and the same fire gate the row read **0.056** in
    # MuJoCo against **0.445** in the twin.  Hold the sample, and let the age come from its capture
    # stamp the way the twin's `meas_age` does.
    held = None
    for k in range(steps):
        t = (k + 1) * dt
        state = gimbal.state
        plates, normals = ring.state(t)
        emitted = None
        phase = None                      # set by the ring / ring_track branches below
        if t - last_frame_t >= frame_period - 1e-9:
            last_frame_t = t
            dets = sensor.step(t, plates, [math.atan2(n[1], n[0]) for n in normals],
                               state["yaw"], state["pitch"], muzzle_world=muzzle)
            emitted = max(dets, key=lambda d: d.confidence, default=None)
            if emitted is not None:
                held = emitted
        best = emitted if emitted is not None else held
        if best is None:
            pnp = PnPObservation(
                timestamp=t - builder.max_measurement_age_s, target_valid=False, target_id=0,
                armor_id=0, x=0.0, y=0.0, z=0.0, armor_yaw=0.0, confidence=0.0)
        else:
            # The observation contract the actor was trained on (its own `_obs()`):
            #   target_valid = "a *new* frame arrived on this control step" (the training twin sees a
            #   frame on ~1/3 of its 100 Hz steps because the camera runs at 24-45 Hz), and
            #   confidence   = clamp(1 - range/12, 0.05, 0.99) while fresh, 0 once held.
            # Measured before this fix (scripts/diag_obs_channels.py): the harness fed valid=0.97 and
            # confidence 0.562 against the twin's 0.33 / 0.222 -- the same channel carrying two
            # different meanings, which is what pushed the fire logit from +8.8 (twin) to +0.03.
            is_fresh = emitted is not None
            rng_m = float(np.linalg.norm(best.position() - muzzle))
            conf = float(np.clip(1.0 - rng_m / 12.0, 0.05, 0.99)) if is_fresh else 0.0
            pnp = dataclasses.replace(best, target_valid=bool(is_fresh), confidence=conf)
        # the twin's `meas_age`: time since the measurement was captured (equals the transport
        # latency right after a fresh frame, grows while frames are missing) and saturating at the
        # same ceiling the environment uses (`ChainVecCfg.max_latency_s`): the actor was never shown
        # an age above it, so a harness that keeps counting would be feeding it OOD input.
        raw_age_s = (float(t - best.timestamp) if best is not None else float(max_age_s))
        age_s = min(raw_age_s, max_age_s)      # what the actor sees (clipped to the training ceiling)
        obs = builder.build(pnp,
                            GimbalObservation(timestamp=t, yaw=state["yaw"], pitch=state["pitch"],
                                              yaw_velocity=state["yaw_rate"],
                                              pitch_velocity=state["pitch_rate"],
                                              imu_yaw_rate=state["yaw_rate"],
                                              imu_pitch_rate=state["pitch_rate"]),
                            ShooterObservation(bullet_speed_mps, 0.01), now=t, dt=dt,
                            previous_action=prev_action, age_s=age_s)
        if obs_log is not None:
            # goal 22 debugging: the observation the actor is actually handed, so the twin and the
            # harness can be compared channel by channel (scripts/diag_obs_channels.py)
            obs_log.append(np.array(obs, dtype=float))
        # the trigger still needs a *fresh* frame (the twin's gate requires `meas_valid`), while the
        # aim path runs on the held measurement, exactly as the environment does
        delta, fire_req = policy(obs, emitted is not None)
        # goal §24's fallback, as a deployment rule: once the newest frame is older than
        # `stale_hold_s`, stop feeding the stale measurement into the ballistic solve and hold the
        # current joint position with the trigger disabled, instead of chasing a target that has
        # moved since the frame was captured.  Measured motivation: with 31 % of frames lost the
        # delivered correction costs -0.32 hit rate (`diag_dropout_row.py`); `stale_hold_s` is the
        # rule that keeps the correction out of the regime it was never trained in.
        # the *unclipped* age decides: the observation saturates at 0.12 s, so a rule that compared
        # against the clipped value could never fire (measured: identical numbers for 0.12/0.15/off)
        stale = stale_hold_s is not None and raw_age_s > float(stale_hold_s)
        if stale:
            out = pid.step(state["yaw"], state["pitch"], state["yaw"], state["pitch"],
                           state["yaw_rate"], state["pitch_rate"], dt)
            torque = _scaled_torque(out, loop_gain)
            fire_req = False
        elif best is not None:
            # same residual semantics as the training environment: analytic CV lead + the policy's
            # correction on top (goal §4), so the correction means the same thing in both places
            lead = held_lead
            # The twin only refreshes its CV base when a *new* frame arrives (frames arrive at
            # 24-45 Hz, the control loop runs at 100 Hz), and it divides by the arrival gap.  Doing
            # the two-point difference on every control step instead divides PnP noise by 10 ms and
            # inflates the lead by ~3x -- measured: the commanded aim then ran 20-112 deg away from
            # the bore and the same ONNX scored 0/19 in MuJoCo.  Keep the cadence identical.
            new_frame = prev_seen_ts is None or best.timestamp > prev_seen_ts + 1e-9
            if new_frame:
                if prev_measurement is not None and t - prev_measurement_t > 1e-6:
                    flight = float(np.linalg.norm(best.position() - muzzle)) / bullet_speed_mps
                    if base_lead == "ring":
                        # same construction as the twin's `_base_lead(base_lead="ring")`: place the
                        # ring centre from the measured plate normal, take omega from the phase
                        # difference between the two newest frames and rotate the plate by
                        # omega * flight.  A ring-trained actor corrects *this* lead; feeding it the CV
                        # lead instead would ask it to correct a different quantity (the defect found in
                        # the OOD sweep and the eval bundle on 2026-09-23).
                        yaw = float(best.armor_yaw)
                        normal = np.array([math.cos(yaw), math.sin(yaw), 0.0])
                        centre = best.position() - ring_radius_m * normal
                        centre[2] = best.position()[2]
                        phase = math.atan2(best.position()[1] - centre[1],
                                           best.position()[0] - centre[0])
                        if prev_phase is not None:
                            dphase = (phase - prev_phase + math.pi) % (2.0 * math.pi) - math.pi
                            omega = dphase / max(t - prev_measurement_t, 1e-6)
                            future = phase + omega * flight
                            ahead = centre.copy()
                            ahead[0] = centre[0] + ring_radius_m * math.cos(future)
                            ahead[1] = centre[1] + ring_radius_m * math.sin(future)
                            lead = ahead - best.position()
                        prev_phase = phase
                    elif base_lead == "ring_track":
                        # same coasting/smoothed tracker as the twin's base_lead="ring_track": the
                        # harness must use the base the policy was trained on (the fourth such
                        # mismatch found on 2026-09-23).  Only the tracker *state* is updated here:
                        # the lead is re-evaluated on every tick below, because the twin coasts it
                        # between frames rather than holding it.
                        yaw = float(best.armor_yaw)
                        normal = np.array([math.cos(yaw), math.sin(yaw), 0.0])
                        centre = best.position() - ring_radius_m * normal
                        centre[2] = best.position()[2]
                        phase = math.atan2(best.position()[1] - centre[1],
                                           best.position()[0] - centre[0])
                        if track["phase"] is not None:
                            dphase = (phase - track["phase"] + math.pi) % (2.0 * math.pi) - math.pi
                            omega_meas = dphase / max(t - track["t"], 1e-6)
                            track["omega"] = (0.5 * track["omega"] + 0.5 * omega_meas
                                              if track["init"] else omega_meas)
                        else:
                            track["omega"] = 0.0
                        # goal 11: the coast has to start where the *image* was taken.  Anchoring it at
                        # the arrival tick makes a delayed frame look current, so the lead lags by the
                        # vision latency and a 4-plate ring folds that lag modulo 90 deg (the non-monotone
                        # curve in docs/LATENCY_CURVE_20260926.md).  The twin's
                        # `ring_track_capture_t` is the same switch; the delivered arm trained with the
                        # arrival anchor, so False stays the default until the task is retrained.
                        track["phase"], track["centre"] = phase, centre
                        track["t"] = float(best.timestamp) if ring_track_capture_t else t
                        track["init"] = True
                    else:
                        velocity = (best.position() - prev_measurement) / (t - prev_measurement_t)
                        lead = velocity * flight
                prev_measurement = best.position()
                prev_measurement_t = t
                prev_seen_ts = best.timestamp
                if phase is not None:      # a measured phase is what the gate's estimator wants
                    if gate_estimator == "id":
                        rate_est.update(t, float(best.armor_yaw), int(best.armor_id))
                    else:
                        rate_est.update(t, float(phase))
            if base_lead == "ring_track":
                # coasting form, re-evaluated every tick exactly as the twin's `_base_lead` is
                if track["init"]:
                    flight_now = float(np.linalg.norm(best.position() - muzzle)) / bullet_speed_mps
                    lead = _ring_track_lead(track, t, flight_now, best.position(), ring_radius_m)
                else:
                    lead = np.zeros(3)
            else:
                held_lead = lead.copy()
            # goal §24-style deployment rule (`STATIC_GATE_20260924.md`): while the *estimated* spin is
            # below the threshold the analytic base is already exact and the learned correction only
            # adds noise (it costs the delivered artefact 2.1 hits per episode in the twin).  The
            # estimate used here is this harness's own smoothed dphase/dt -- the same number the
            # deployment bridge computes from consecutive frames.
            gate_rate = (rate_est.rate if rate_est.ready else float(track["omega"]))
            if static_gate_omega_truth is not None and base_lead in ("ring", "ring_track"):
                # oracle-style analysis (goal §23): the same gate driven by the *true* ring rate instead
                # of anything reconstructed from the measurements.  Its purpose is to price the tracker
                # channel the actor's observation does not carry (REGIME_SELECTOR_20260924.md): the twin
                # says a truth-omega gate is worth +0.74 hits/episode, and this measures the same thing in
                # the independent engine.
                truth_rate = abs(float(ring.rate(t)))
                if truth_rate < float(static_gate_omega_truth):
                    delta = np.zeros_like(delta)
            if static_gate_omega is not None and base_lead in ("ring", "ring_track"):
                # Measured 2026-09-26: without a dwell the gate closes on every *brief* slowdown -- with an
                # accurate estimator that includes the instant of each spin reversal, where the correction is
                # worth keeping (20 rad/s: 0.458 -> 0.409 with the id estimator and no dwell), while the
                # folding naive estimator only looked good there because its noise kept the gate open.
                # Requiring the estimate to stay low for `gate_dwell_s` keeps the static benefit and drops the
                # transient closures.
                if abs(gate_rate) < float(static_gate_omega):
                    low_since = float(gate_low_since)
                    gate_low = 0.0 if low_since < 0.0 else float(t) - low_since
                else:
                    gate_low = 0.0
                gate_low_since = float(t) if gate_low == 0.0 else low_since
                if gate_low >= float(gate_dwell_s) - 1e-12:
                    delta = np.zeros_like(delta)
            hit_point = best.position() + lead + delta
            solution = solver.solve(hit_point, bullet_speed_mps, muzzle_position=muzzle)
            if solution.valid:
                # deployment-side trim (goal 30): a constant bias on the commanded elevation, the way a
                # gun-bore calibration offset is applied, so one artefact can be re-scored without
                # touching the policy or its training distribution
                ref_pitch = solution.pitch + math.radians(elevation_trim_deg)
                cmd_history.append((solution.yaw, ref_pitch))
                if len(cmd_history) > cmd_latency_steps + 2:
                    cmd_history.pop(0)
                if command_period_s > 0.0 or cmd_latency_s > 0.0:
                    # zero-order hold at the command rate, plus the transport delay in whole commands
                    if cmd_ref is None or k % command_steps == 0:
                        cmd_ref = cmd_history[max(0, len(cmd_history) - 1 - cmd_latency_steps)]
                else:
                    cmd_ref = (solution.yaw, ref_pitch)
                cmd_yaw, cmd_pitch = cmd_ref
                out = pid.step(cmd_yaw, cmd_pitch, state["yaw"], state["pitch"],
                               state["yaw_rate"], state["pitch_rate"], dt)
                torque = _scaled_torque(out, loop_gain)
                # the deployment gate (configs/deployment.yaml): only fire when the bore is close
                # to the commanded aim point -- the same gate the training environment applies
                bore_now = np.array([math.cos(state["pitch"]) * math.cos(state["yaw"]),
                                     math.cos(state["pitch"]) * math.sin(state["yaw"]),
                                     math.sin(state["pitch"])])
                # the gate and §18's tracking error read the *commanded* reference (on the robot the gate
                # runs on the NUC, i.e. against the command it sent), so both use the held/delayed one
                aim_dir = np.array([math.cos(cmd_pitch) * math.cos(cmd_yaw),
                                    math.cos(cmd_pitch) * math.sin(cmd_yaw),
                                    math.sin(cmd_pitch)])
                on_target = math.degrees(math.acos(float(np.clip(float(bore_now @ aim_dir),
                                                                 -1.0, 1.0)))) <= 3.0
                # goal 18's tracking error, in the twin's own sense: the bore against the *commanded
                # reference* (which already contains the ballistic super-elevation), not against the
                # straight line to the measurement -- the two differ by ~1.7 deg at 4.7 m, which is why
                # the harness's mean_aim_error_deg could never be compared with the twin's number
                track_errors.append(math.degrees(math.acos(float(np.clip(float(bore_now @ aim_dir),
                                                                       -1.0, 1.0)))))
                if debug and k < 40 and k % 5 == 0:
                    print(f"[debug] k={k:3d} ref_err={math.degrees(math.acos(float(np.clip(float(bore_now @ aim_dir), -1.0, 1.0)))):6.2f}deg "
                          f"gate={on_target} fire_req={fire_req} delta={np.round(delta,3).tolist()}")
                if fire_req:
                    fire_errors.append(math.degrees(math.acos(float(np.clip(
                        float(bore_now @ aim_dir), -1.0, 1.0)))))
                    fire_az.append(math.degrees(math.atan2(bore_now[1], bore_now[0])
                                                - math.atan2(aim_dir[1], aim_dir[0])))
                    fire_el.append(math.degrees(math.asin(float(np.clip(bore_now[2], -1.0, 1.0)))
                                                - math.asin(float(np.clip(aim_dir[2], -1.0, 1.0)))))
                fire_req = fire_req and on_target
            else:
                torque = (0.0, 0.0)
            bore = np.array([math.cos(state["pitch"]) * math.cos(state["yaw"]),
                             math.cos(state["pitch"]) * math.sin(state["yaw"]),
                             math.sin(state["pitch"])])
            to_plate = best.position() - muzzle
            aim_errors.append(math.degrees(math.acos(float(np.clip(
                float(np.dot(bore, to_plate / np.linalg.norm(to_plate))), -1.0, 1.0)))))
        else:
            torque = (0.0, 0.0)
        new_state = gimbal.step(torque[0], torque[1], dt)
        fire_timer = max(0.0, fire_timer - dt)
        if emitted is not None and fire_req and fire_timer <= 0.0:
            shots += 1
            fire_timer = 0.1
            # Test the impact against the armour *at impact time*: a ring at 20 rad/s travels ~4 rad
            # during the flight, so the launch-time snapshot this used to pass scored a shot aimed at
            # where the plate no longer is as a hit (the training twin sweeps the moving plate every
            # step).  ``t`` is the launch time and ``ring`` is deterministic, so the callable is exact.
            result = simulate_shot(muzzle, new_state["yaw"], new_state["pitch"], bullet_speed_mps,
                                   plates, normals, dt=shot_dt,
                                   plates_fn=lambda since: ring.state(t + since))
            if result.hit:
                # the shared metric of ENGINE_DIFFERENCE_20260925.md: for a shot that crossed a plate
                # plane, how far from the plate's centre did it land?  Same definition the twin is scored
                # with, so the two engines can finally be compared on one ruler
                at_impact = ring.state(t + result.flight_time)[0]
                hit_miss_mm.append(float(np.min(np.linalg.norm(at_impact - result.impact_point, axis=1)))
                                   * 1000.0)
                hits += 1
                episode_hit = True
                if first_hit_t is None:
                    first_hit_t = float(t)
                miss_m = float(np.min(np.linalg.norm(at_impact - result.impact_point, axis=1)))
                if miss_m <= 0.135 / 4.0:          # the twin's centre-hit half-size (goal 14/18)
                    center_hits += 1
            if shot_log is not None:
                # goal 21 difference report: the launch state, so this shot can be re-judged by the
                # other engine's hit test offline instead of guessing which of the two disagreed
                shot_log.append({"t": float(t), "muzzle": np.array(muzzle, dtype=float).tolist(),
                                 "yaw": float(new_state["yaw"]), "pitch": float(new_state["pitch"]),
                                 "bullet_speed_mps": float(bullet_speed_mps),
                                 "plates": np.array(plates, dtype=float).tolist(),
                                 "normals": np.array(normals, dtype=float).tolist(),
                                 # the ring is deterministic, so a referee can rebuild the armour at
                                 # impact time instead of judging against the launch snapshot
                                 "motion": {"kind": "ring",
                                            "params": {"distance_m": float(ring.distance),
                                                       "height_m": float(ring.height),
                                                       "ring_radius_m": float(ring.radius),
                                                       "spin_rad_s": float(ring.spin),
                                                       "velocity_mps": [float(v) for v in ring.velocity],
                                                       "spin_accel_rad_s2": float(ring.spin_accel),
                                                       "spin_sine_amp_rad_s": float(ring.spin_sine_amp),
                                                       "spin_sine_hz": float(ring.spin_sine_hz),
                                                       "two_plate": bool(ring.two_plate)},
                                            "t0": float(t)},
                                 "engine_hit": bool(result.hit)})
        prev_action = [float(delta[0]), float(delta[1]), float(delta[2]),
                       1.0 if fire_req else -1.0]
    return {
        "spin_rad_s": spin_rad_s,
        "seed": int(seed),
        "seconds": float(seconds),
        "shots": shots,
        "hits": hits,
        "hit_rate": (hits / shots) if shots else 0.0,
        "mean_aim_error_deg": float(np.mean(aim_errors)) if aim_errors else float("nan"),
        # ENGINE_DIFFERENCE_20260925.md's shared metric: for a shot that crossed a plate plane, how far
        # from the plate's centre did it land?  Same definition the twin's shots are scored with.
        "hit_miss_mm": [float(value) for value in hit_miss_mm],
        "hit_miss_mm_p50": float(np.percentile(hit_miss_mm, 50)) if hit_miss_mm else None,
        "hit_miss_mm_p90": float(np.percentile(hit_miss_mm, 90)) if hit_miss_mm else None,
        # the rest of goal 18's metric list, in the twin's own definitions so the two engines' columns in
        # ENGINE_DIFFERENCE_20260925.md finally mean the same thing
        "miss_rate": ((shots - hits) / shots) if shots else 0.0,
        "center_hits": center_hits,
        "center_hit_rate": (center_hits / hits) if hits else 0.0,
        "shots_per_hit": (shots / hits) if hits else None,
        "time_to_first_hit_s": first_hit_t,
        "tracking_error_deg": float(np.mean(track_errors)) if track_errors else float("nan"),
        "tracking_error_deg_p95": float(np.percentile(track_errors, 95)) if track_errors else float("nan"),
        "fire_error_deg_median": float(np.median(fire_errors)) if fire_errors else float("nan"),
        "fire_error_deg_p95": float(np.percentile(fire_errors, 95)) if fire_errors else float("nan"),
        "fire_error_deg_max": float(np.max(fire_errors)) if fire_errors else float("nan"),
        "fire_az_deg_mean": float(np.mean(fire_az)) if fire_az else float("nan"),
        "fire_az_deg_absmean": float(np.mean(np.abs(fire_az))) if fire_az else float("nan"),
        "fire_el_deg_mean": float(np.mean(fire_el)) if fire_el else float("nan"),
        "fire_el_deg_absmean": float(np.mean(np.abs(fire_el))) if fire_el else float("nan"),
        "first_hit_fraction": 1.0 if episode_hit else 0.0,
        "frames_seen": sensor.frames_emitted,
        "frames_dropped": sensor.frames_dropped,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", choices=("baseline", "onnx"), default="baseline")
    ap.add_argument("--onnx", default=str(ROOT / "exports" / "actor.onnx"))
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 5.0, 10.0, 15.0, 20.0])
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--seed", type=int, default=0,
                    help="single scenario seed (kept for compatibility; --seeds overrides)")
    ap.add_argument("--distances", type=float, nargs="+", default=None,
                    help="goal 22/9: score each spin at these distances as well; the delivered model was "
                         "trained with an 8-12 m bucket, so 5 m alone is not its operating envelope")
    ap.add_argument("--seeds", type=int, nargs="+", default=None,
                    help="run every spin once per seed and report the mean plus its spread -- the "
                         "same strict protocol the twin-side tables use")
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports" / "mujoco_eval.json"))
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--force_fire", action="store_true",
                    help="ablation: ignore the learned trigger, fire whenever the gate allows")
    ap.add_argument("--camera_hz", type=float, default=30.0,
                    help="camera cadence of the harness; the twin runs 24-45 Hz")
    ap.add_argument("--gate_dwell_s", type=float, default=0.0,
                    help="require the estimated |omega| to stay below the gate for this long before dropping "
                         "the correction (0 keeps the delivered behaviour); measured 2026-09-26: without it "
                         "an accurate estimator closes the gate at every spin reversal")
    ap.add_argument("--gate_estimator", default="naive", choices=("naive", "id"),
                    help="which rate estimate the static gate reads: 'naive' keeps RotationRateEstimator "
                         "(accurate at zero spin, folding above it), 'id' uses IdPhaseEstimator with the "
                         "reported plate index (p50 0.16 rad/s at every spin)")
    ap.add_argument("--ring_track_capture_t", action="store_true",
                    help="anchor the ring tracker's coast at the measurement's exposure time instead of the "
                         "tick it arrived on (goal 11); the twin's ChainVecCfg.ring_track_capture_t is the "
                         "same switch")
    ap.add_argument("--command_period_s", type=float, default=0.0,
                    help="command-path hold period in seconds (the NUC's control loop was measured at "
                         "19-20 Hz, i.e. 0.05); 0 keeps the historical 100 Hz command path")
    ap.add_argument("--cmd_latency_s", type=float, default=0.0,
                    help="transport delay of the command (ROS -> CAN -> firmware), seconds")
    ap.add_argument("--latency_ms", type=float, default=None,
                    help="fixed vision latency in ms (goal 21 'latency sensitivity'); default keeps "
                         "the configured 5-70 ms draw")
    ap.add_argument("--base_lead", default="cv", choices=("cv", "ring", "ring_track"),
                    help="analytic base the policy was trained to correct; must match training")
    ap.add_argument("--bullet_speed", type=float, default=25.0,
                    help="goal 22's 'low bullet speed' row (nominal is 25 m/s)")
    ap.add_argument("--target_vy", type=float, default=0.0,
                    help="lateral target speed in m/s (goal 22 'translation' / 'spin + move')")
    ap.add_argument("--spin_accel", type=float, default=0.0,
                    help="ring angular acceleration in rad/s^2 (goal 22 'spin reversal' proxy)")
    ap.add_argument("--spin_sine_amp", type=float, default=0.0,
                    help="goal 9 'variable spin': omega(t) = spin + amp*sin(2*pi*f*t), not clipped, "
                         "so a large amplitude reverses the ring through zero")
    ap.add_argument("--spin_sine_hz", type=float, default=0.0,
                    help="frequency of --spin_sine_amp in Hz (0 disables)")
    ap.add_argument("--dropout_p", type=float, default=None,
                    help="per-frame PnP dropout probability (goal 22 'PnP dropout')")
    ap.add_argument("--ring_radius_m", type=float, default=0.3205,
                    help="ring radius the target actually carries; the twin randomises it 0.92-1.08x, "
                         "so a comparison against twin rows must quote which radius was used")
    ap.add_argument("--two_plate", action="store_true",
                    help="goal 9: the target carries only the two opposite plates (the other pair is "
                         "parked below the floor, exactly as the twin does)")
    ap.add_argument("--elevation_trim_deg", type=float, default=0.0,
                    help="constant bias added to the commanded elevation (goal 30 gun-bore trim); a "
                         "delivery-side knob, not a training change")
    ap.add_argument("--loop_damping", type=float, default=None,
                    help="goal 12 shape axis in this engine: scale the PID command to move the closed "
                         "loop away from the measured 25.8 %% overshoot towards the twin's damping axis")
    ap.add_argument("--static_gate_omega_truth", type=float, default=None,
                    help="oracle analysis only: zero the action delta when the *true* |ring rate| is "
                         "below this threshold (prices the tracker channel the observation lacks)")
    args = ap.parse_args(argv)
    policy = (OnnxPolicy(args.onnx) if args.policy == "onnx" else BaselinePolicy())
    if args.force_fire:
        policy = ForceFirePolicy(policy)
    seeds = list(args.seeds) if args.seeds else [args.seed]

    def once(spin: float, seed: int, distance: float = 5.0) -> dict:
        return run_scenario(spin, policy, seconds=args.seconds, seed=seed, debug=args.debug,
                            distance_m=distance,
                            camera_hz=args.camera_hz, latency_ms=args.latency_ms,
                            base_lead=args.base_lead, bullet_speed_mps=args.bullet_speed,
                            target_velocity_mps=(0.0, args.target_vy, 0.0),
                            spin_accel_rad_s2=args.spin_accel,
                            spin_sine_amp_rad_s=args.spin_sine_amp,
                            command_period_s=args.command_period_s, cmd_latency_s=args.cmd_latency_s,
                       ring_track_capture_t=args.ring_track_capture_t,
                       gate_estimator=args.gate_estimator,
                       gate_dwell_s=args.gate_dwell_s,
                       spin_sine_hz=args.spin_sine_hz, dropout_p=args.dropout_p,
                            static_gate_omega_truth=args.static_gate_omega_truth,
                            loop_damping=args.loop_damping,
                            elevation_trim_deg=args.elevation_trim_deg,
                            two_plate=bool(args.two_plate),
                            ring_radius_m=float(args.ring_radius_m))

    distances = list(args.distances) if args.distances else [5.0]
    per_seed: dict[str, list[dict]] = {}
    for spin in args.spins:
        for distance in distances:
            key = (f"spin_{spin:g}_rad_s_d{distance:g}m" if len(distances) > 1
                   else f"spin_{spin:g}_rad_s")
            per_seed[key] = [once(spin, seed, distance) for seed in seeds]
    results = {name: (runs[0] if len(runs) == 1 else aggregate(runs))
               for name, runs in per_seed.items()}
    report = {"engine": "mujoco", "policy": args.policy,
              "policy_path": args.onnx if args.policy == "onnx" else None,
              "asset": "gimbal_lab/assets/gimbal.xml", "seconds": args.seconds,
              "force_fire": bool(args.force_fire),
              "camera_hz": args.camera_hz,
              "latency_ms": args.latency_ms,
        "command_period_s": args.command_period_s,
        "ring_track_capture_t": bool(args.ring_track_capture_t),
        "gate_estimator": args.gate_estimator,
        "gate_dwell_s": args.gate_dwell_s,
        "cmd_latency_s": args.cmd_latency_s,
              "base_lead": args.base_lead,
              "bullet_speed_mps": args.bullet_speed,
              "target_vy_mps": args.target_vy,
              "spin_accel_rad_s2": args.spin_accel,
              "dropout_p": args.dropout_p,
              "spin_sine_amp_rad_s": args.spin_sine_amp,
              "spin_sine_hz": args.spin_sine_hz,
              "static_gate_omega_truth": args.static_gate_omega_truth,
              "loop_damping": args.loop_damping,
              "elevation_trim_deg": args.elevation_trim_deg,
              "two_plate": bool(args.two_plate),
              "ring_radius_m": float(args.ring_radius_m),
              "seeds": seeds,
              "distances_m": distances,
              "scenarios": results}
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    for name, values in results.items():
        print(f"[mujoco] {name:16s} hit={values['hit_rate']:.3f} shots={values['shots']:3d} "
              f"aim_err={values['mean_aim_error_deg']:.2f}deg")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
