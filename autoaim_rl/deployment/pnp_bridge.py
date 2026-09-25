"""Run the exported actor on a *real* PnP stream -- the missing half of shadow mode (goal §26/§27).

The robot side already has a traditional pipeline (`sim2real/autoaim_pipeline.py`: YOLO -> PnP ->
per-plate tracks -> gimbal rates) and a recorder for RL-vs-traditional comparisons
(`deployment/shadow_mode.py`, goal §27).  What was missing is the piece in between: something that
takes the same measurements the traditional controller sees, rebuilds the **exact** observation
contract the actor was trained on, runs the ONNX with its hidden state carried across ticks, adds the
analytic lead the actor corrects, solves the ballistic problem and hands the result to the safety
wrapper.

This module is that piece.  It actuates nothing: `step()` returns an :class:`RlCommand` and the caller
decides whether to send it (stage 2/3) or only log it next to the traditional output (stage 1).

Contract notes (the parts that must not drift):

* observation = ``common.observations.builder.ObservationBuilder``, 21 numbers, the same builder the
  training environment and the MuJoCo harness use;
* ``target_valid`` = *a new frame arrived on this tick* (not "the held sample is still young") -- the
  distinction that cost the MuJoCo harness 8 hits per row until it was fixed
  (`evaluation/reports/OBS_CONTRACT_FIX_20260923.md`);
* ``confidence`` = ``clip(1 - range/12, 0.05, 0.99)`` while fresh, ``0`` while holding;
* ``measurement_age`` grows while holding and saturates at 0.12 s, the ceiling the actor trained with;
* the actor outputs a *correction* on top of the environment's ``ring_track`` lead; the lead is
  rebuilt here from the same measurements (centre = plate - R * normal, phase/omega from consecutive
  frames), never from simulator truth.
"""

from __future__ import annotations

from dataclasses import dataclass
import dataclasses
import json
import math
from pathlib import Path
from typing import Callable, Sequence

import numpy as np

from ballistic.solver import BallisticSolver
from common.interfaces import GimbalObservation, PnPObservation, ShooterObservation
from common.observations.builder import ObservationBuilder
from common.estimators import IdPhaseEstimator, RotationRateEstimator
from deployment.safety import SafetyWrapper, load_limits
from deployment.onnx_runtime import ActorMeta

RING_RADIUS_M = 0.3205
AGE_CEILING_S = 0.12              # must match ChainVecCfg.max_latency_s


@dataclass(frozen=True)
class PlateSample:
    """One PnP frame for one armour plate, world frame (muzzle at the origin, +z up), metres/rad."""

    position: np.ndarray
    armor_yaw: float
    confidence: float
    capture_t: float
    # Which plate of the ring this is.  The detector reports it with every point, and the regime gate's
    # id-carrying rate channel needs it: without the index that channel folds exactly like the plain
    # estimator (common/estimators.IdPhaseEstimator; evaluation/reports/rate_channel_options.json).
    armor_id: int = 0


@dataclass(frozen=True)
class RlCommand:
    delta: np.ndarray            # the actor's hit-point correction, world frame
    yaw_ref: float
    pitch_ref: float
    flight_time: float
    fire: bool
    tracking: bool
    obs: np.ndarray
    reason: str = "ok"
    # goal 27: the absolute aim point this command targets (measurement + lead + delta).  Logged
    # instead of reconstructed later, because the offline shadow analysis needs the predicted POINT,
    # not only the yaw/pitch pair.  None keeps older callers working.
    hit_point: np.ndarray | None = None


class PnpActorBridge:
    """Measurement stream in, gimbal reference + trigger out.  Holds no robot state of its own."""

    def __init__(self, onnx_path: str | Path | None = None, *,
                 policy_fn: Callable[[np.ndarray, np.ndarray], tuple[np.ndarray, float, np.ndarray]]
                 | None = None,
                 onnx_paths: Sequence[str | Path] | None = None,
                 sessions: Sequence | None = None,
                 base_lead: str = "ring_track", bullet_speed_mps: float = 25.0,
                 safety: SafetyWrapper | None = None, ring_radius_m: float = RING_RADIUS_M,
                 max_age_s: float = AGE_CEILING_S, dt: float = 0.01,
                 ring_track_capture_t: bool = False,
                 tuning=None,
                 gate_estimator: str = "naive", gate_dwell_s: float = 0.0,
                 static_gate_omega: float | None = None) -> None:
        if base_lead not in ("ring_track", "ring", "cv"):
            raise ValueError(f"base_lead {base_lead!r} is not one the actor was trained with")
        self.base_lead = base_lead
        # goal §11: anchor the ring tracker's coast at the *exposure* time the message carries, or (the
        # default, and what the delivered arm trained with) at the tick it arrived.  Flipping one side
        # alone rebuilds a different base than the actor corrects -- see `_lead` and
        # docs/LATENCY_CURVE_20260926.md.
        self.ring_track_capture_t = bool(ring_track_capture_t)
        # Which rate channel the static gate reads (see `reset` for why the choice matters), and how long
        # the estimate has to stay low before the correction is dropped.  Both default to the behaviour the
        # delivered arm was shipped with.
        if gate_estimator not in ("naive", "id"):
            raise ValueError(f"unknown gate_estimator {gate_estimator!r}")
        self.gate_estimator = str(gate_estimator)
        self.gate_dwell_s = float(gate_dwell_s)
        self._gate_low_since: float | None = None
        # Goal §30's field tuning.  The other line already consumes it (sim2real/autoaim_pipeline.py);
        # this bridge did not, so on the twin line the hot-reloadable knobs a range session adjusts
        # (bullet speed, lead time scale, policy rate scale, aim bias, trigger cooldown/tolerance) were
        # inert.  ``tuning`` is a ``FieldTuning`` or anything with ``get()`` (``TuningFile``, mtime-based
        # hot reload); None keeps every knob at the config's value.
        self._tuning_source = tuning
        self._tuning = None
        self.lead_time_scale = 1.0
        self.policy_rate_scale = 1.0
        self.aim_bias_yaw_rad = 0.0
        self.aim_bias_pitch_rad = 0.0
        self._last_aim: tuple[float, float, float] | None = None
        self.bullet_speed_mps = float(bullet_speed_mps)
        self.ring_radius_m = float(ring_radius_m)
        self.max_age_s = float(max_age_s)
        self.dt = float(dt)
        # goal §24-style deployment rule, measured in `evaluation/reports/STATIC_GATE_20260924.md`:
        # while the target is not rotating, the analytic base is already exact and the learned
        # correction is noise (it costs 0.75-2.1 hits per episode).  With `static_gate_omega` set, the
        # correction is dropped when the *estimated* |omega| (the same smoothed estimate the ring_track
        # lead uses) is below it; the learned trigger keeps running.
        self.static_gate_omega = None if static_gate_omega is None else float(static_gate_omega)
        self.builder = ObservationBuilder(max_measurement_age_s=0.25)
        self.solver = BallisticSolver(muzzle_offset_m=0.0)
        self.safety = safety or SafetyWrapper(load_limits())
        self.position_sanity = PositionSanity()
        self.hidden_size = 128
        self._policy_fn = policy_fn
        self.session = None
        # One session is the normal case; a *list* runs an ensemble (goal §19/§23): every member gets
        # its own hidden state and the outputs are combined per tick (mean correction, majority
        # trigger), which is what `scripts/eval_ensemble.py` measured.
        self.sessions: list = list(sessions) if sessions is not None else []
        if policy_fn is None and not self.sessions:
            paths = list(onnx_paths) if onnx_paths else ([onnx_path] if onnx_path else [])
            if not paths:
                raise ValueError("one of onnx_path, onnx_paths, sessions or policy_fn is required")
            import onnxruntime as ort

            options = ort.SessionOptions()
            options.intra_op_num_threads = 1        # reproducible, and the actor is tiny
            options.inter_op_num_threads = 1
            for path in paths:
                self.sessions.append(ort.InferenceSession(str(path), sess_options=options,
                                                          providers=["CPUExecutionProvider"]))
                meta = Path(str(path)).with_suffix(".json")
                if meta.exists():
                    payload = json.loads(meta.read_text(encoding="utf8"))
                    self.hidden_size = max(self.hidden_size, int(payload.get("hidden_size",
                                                                             self.hidden_size)))
                    # goal 0.15: the correction is a residual on the analytic base, so the sidecar's own
                    # record has to agree with the bridge's choice -- refusing here is cheaper than
                    # discovering it on the robot (common/task_identity.py has the incident)
                    ActorMeta(obs_dim=int(payload.get("obs_dim", self.builder.obs_dim)),
                              base_lead=str(payload.get("base_lead", ""))).verify_base(self.base_lead)
        self.session = self.sessions[0] if self.sessions else None
        self.obs_dim = int(self.builder.obs_dim)
        self.reset()
        self.poll_tuning()          # adopt the file's knobs before the first tick (goal §30)

    def poll_tuning(self) -> None:
        '''Adopt the latest field tuning (hot reload).  A no-op when no source is configured.'''

        source = self._tuning_source
        if source is None:
            return
        tuning = source.get() if hasattr(source, "get") else source
        if tuning is self._tuning:
            return
        self._tuning = tuning
        self.bullet_speed_mps = float(tuning.bullet_speed_mps)
        self.lead_time_scale = float(tuning.lead_time_scale)
        self.policy_rate_scale = float(tuning.policy_rate_scale)
        self.aim_bias_yaw_rad, self.aim_bias_pitch_rad = tuning.aim_bias_rad()
        # the safety limits are frozen dataclasses: rebuild them with the tuned fire permission
        limits = self.safety.limits
        self.safety.limits = dataclasses.replace(
            limits,
            fire=dataclasses.replace(limits.fire,
                                     cooldown_s=float(tuning.fire_cooldown_s),
                                     max_aim_error_deg=float(tuning.fire_angle_tol_deg),
                                     max_measurement_age_s=float(tuning.fresh_s)))

    # -- lifecycle ---------------------------------------------------------------------------
    def reset(self) -> None:
        self.hidden = [np.zeros((1, 1, self.hidden_size), np.float32)
                       for _ in self.sessions] or [np.zeros((1, 1, self.hidden_size), np.float32)]
        # zeroed like the twin's `prev_action` (ChainVecEnv.reset): the channel's training values are a
        # 0/1 trigger plus metre-scale corrections, so -1 in the trigger slot is off-contract
        self.previous_action = np.zeros(4)
        self._held: PlateSample | None = None
        self._lead_state = {"phase": None, "omega": 0.0, "centre": None, "t": 0.0,
                            "frame_t": None, "frame_phase": None, "anchor_t": None, "init": False}
        # the gate's rate estimate (robust windowed fit); the *lead* keeps the smoothed dphase/dt above,
        # because the actor was trained against that exact base.  "naive" is `RotationRateEstimator`:
        # accurate at zero spin (p50 0.14 rad/s, which is why the gate works there) but folding at spin
        # (p50 5.1 / 10.1 / 19.9 rad/s at 5 / 10 / 20), so it also closes while the target *is* rotating --
        # not what the rule says.  "id" feeds `IdPhaseEstimator` the plate index the detector reports
        # (p50 0.16, p90 <= 2.14, evaluation/reports/rate_channel_options.json).
        self._gate_low_since = None
        self._rate_est = IdPhaseEstimator() if self.gate_estimator == "id" else RotationRateEstimator()
        self._last_aim = None
        self.safety.reset()

    # -- analytic lead the actor corrects ----------------------------------------------------
    def _lead(self, sample: PlateSample, now: float, flight: float, fresh: bool = True) -> np.ndarray:
        """Reconstruction of the environment's ``ring_track`` base from measurements only.

        Mirrors ``ChainVecEnv._base_lead``'s ring_track tracker step for step: predict the phase forward
        with the running rate, correct it on a fresh frame with the residual over one tick, coast while
        frames are missing.  The actor was trained on *that* base, so the robot has to rebuild that one.

        Measured 2026-09-25 (``scripts/probe_lead_parity.py``): the previous version divided the whole
        frame advance by one tick and halved the rate on held ticks, which put the rebuilt base a median
        0.27 m and up to 4.2 m away from the trained one -- against a 0.135 m plate and a +-0.5 m
        correction limit.  The correction is a residual on top of this base, so that mismatch is larger
        than the whole range of what the actor can add.
        """

        yaw = float(sample.armor_yaw)
        normal = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        centre = np.asarray(sample.position, dtype=float) - self.ring_radius_m * normal
        centre[2] = float(sample.position[2])
        phase = math.atan2(float(sample.position[1] - centre[1]),
                           float(sample.position[0] - centre[0]))
        st = self._lead_state
        if st["phase"] is None:
            # First frame: there is no rate yet.  The twin's first tick divides the absolute phase by
            # its 1 ms floor and gets a meaningless rate (one tick, then it settles); the bridge starts
            # from zero instead, which is both safe and the one tick the parity probe skips.
            st["phase"], st["centre"], st["t"] = phase, centre, float(now)
            st["frame_phase"], st["frame_t"] = phase, float(now)
            st["anchor_t"] = float(now)
            st["omega"], st["init"] = 0.0, True
        else:
            # The rate is a phase change per *camera frame*, differenced against the *frame-time* phase:
            # ``frame_t``/``frame_phase`` only advance on a fresh frame, and the blend runs only then --
            # exactly like ``ChainVecEnv._base_lead`` with ``ring_track_frame_dt`` (see
            # docs/RING_TRACK_RATE_20260925.md).  Two defects lived here: dividing a whole frame's phase
            # by one control tick inflated the rate by frame/tick = 3-4x (a *static* target read
            # |omega| = 1.88 rad/s), and differencing against the *coasted* phase made the blend converge
            # to half the true rate.  Together they put the robot's own base lead up to 1.2 rad out at
            # 9.6 m -- 0.3 m of aim error against a 0.135 m plate.
            dt_frame = max(float(now) - float(st["frame_t"]), 1e-3)
            dphase = (phase - float(st["frame_phase"]) + math.pi) % (2.0 * math.pi) - math.pi
            omega_meas = dphase / dt_frame
            if fresh:
                st["omega"] = (0.5 * float(st["omega"]) + 0.5 * omega_meas if st["init"]
                               else omega_meas)
                st["frame_phase"], st["centre"] = phase, centre
                st["phase"] = phase
                # `capture_t` is the exposure time; `frame_t` stays the arrival so the *rate* keeps being a
                # difference of arrivals.  Only the coast's starting point changes.
                st["anchor_t"] = (float(sample.capture_t) if self.ring_track_capture_t else float(now))
                st["frame_t"] = float(now)
        # the commanded lead is re-evaluated every control tick from the coasted phase, like the twin
        anchor = float(st.get("anchor_t", st["frame_t"]))
        st["phase"] = float(st["frame_phase"]) + float(st["omega"]) * (float(now) - anchor)
        st["t"] = float(now)
        future = float(st["phase"]) + float(st["omega"]) * flight
        ahead = np.asarray(st["centre"], dtype=float).copy()
        ahead[0] = float(st["centre"][0]) + self.ring_radius_m * math.cos(future)
        ahead[1] = float(st["centre"][1]) + self.ring_radius_m * math.sin(future)
        return ahead - np.asarray(sample.position, dtype=float)
    # -- policy ------------------------------------------------------------------------------
    def _run_policy(self, obs: np.ndarray) -> tuple[np.ndarray, float]:
        if self._policy_fn is not None:
            mean, logit, self.hidden[0] = self._policy_fn(obs, self.hidden[0])
            return np.asarray(mean, dtype=float).reshape(3), float(logit)
        means, votes = [], []
        for i, session in enumerate(self.sessions):
            mean, logit, self.hidden[i] = session.run(
                None, {"obs": obs.reshape(1, -1).astype(np.float32), "hidden_in": self.hidden[i]})
            means.append(np.asarray(mean[0], dtype=float).reshape(3))
            votes.append(1.0 if float(logit[0]) > 0.0 else 0.0)
        delta = np.mean(means, axis=0)
        # the trigger is a majority vote, so a member that is shut keeps the ensemble honest;
        # the returned value is a ±1 pseudo-logit because that is what the safety layer reads
        return delta, (1.0 if float(np.mean(votes)) > 0.5 else -1.0)

    # -- the tick ----------------------------------------------------------------------------
    def step(self, now: float, sample: PlateSample | None, yaw: float, pitch: float,
             yaw_rate: float = 0.0, pitch_rate: float = 0.0,
             bullet_speed_mps: float | None = None) -> RlCommand:
        """One control tick.  ``sample=None`` means "no new frame this tick" -- the bridge holds."""

        fresh = sample is not None
        if fresh:
            # every sample entering the bridge passes the position sanity check, so a pipeline that
            # forwards a unit direction instead of a metric position is caught here rather than silently
            # producing an observation whose range is always 1 m
            self.position_sanity.observe(sample.position)
            self._held = sample
        held = self._held
        if held is None:
            pnp = PnPObservation(timestamp=now - self.max_age_s, target_valid=False, target_id=0,
                                 armor_id=0, x=0.0, y=0.0, z=0.0, armor_yaw=0.0, confidence=0.0)
            raw_age = self.max_age_s
        else:
            raw_age = max(0.0, float(now) - float(held.capture_t))
            rng_m = float(np.linalg.norm(np.asarray(held.position, dtype=float)))
            conf = float(np.clip(1.0 - rng_m / 12.0, 0.05, 0.99)) if fresh else 0.0
            pnp = PnPObservation(timestamp=float(held.capture_t), target_valid=bool(fresh),
                                 target_id=0, armor_id=0,
                                 x=float(held.position[0]), y=float(held.position[1]),
                                 z=float(held.position[2]), armor_yaw=float(held.armor_yaw),
                                 confidence=conf)
        obs = self.builder.build(
            pnp,
            GimbalObservation(timestamp=float(now), yaw=float(yaw), pitch=float(pitch),
                              yaw_velocity=float(yaw_rate), pitch_velocity=float(pitch_rate),
                              imu_yaw_rate=float(yaw_rate), imu_pitch_rate=float(pitch_rate)),
            ShooterObservation(float(bullet_speed_mps or self.bullet_speed_mps), 0.01),
            now=float(now), dt=self.dt, previous_action=self.previous_action,
            age_s=min(raw_age, self.max_age_s))
        self.poll_tuning()
        mean, logit = self._run_policy(obs)
        # goal §30: the range's policy-rate trim scales the actor's request *before* the safety clamp, so
        # the clamp stays the last line of defence
        delta, info = self.safety.filter_action(
            np.concatenate([mean * self.policy_rate_scale, [logit]]))
        tracking = held is not None
        if not tracking or info["fallback"]:
            # zeroed like the twin's `prev_action` (ChainVecEnv.reset): the trigger slot's training values
            # are 0/1, so a -1 here is off-contract
            self.previous_action = np.zeros(4)
            return RlCommand(np.zeros(3), float(yaw), float(pitch), 0.0, False, False, obs,
                             "no_measurement" if not tracking else "fallback")
        flight = float(np.linalg.norm(np.asarray(held.position, dtype=float))
                       / max(float(bullet_speed_mps or self.bullet_speed_mps), 1e-6))
        lead = (self._lead(held, float(now), flight) if self.base_lead in ("ring", "ring_track")
                else np.zeros(3))
        lead = np.asarray(lead, dtype=float) * self.lead_time_scale      # goal §30's lead trim
        if fresh and self.base_lead in ("ring", "ring_track") and self._lead_state["phase"] is not None:
            if self.gate_estimator == "id":
                self._rate_est.update(float(now), float(sample.armor_yaw), int(sample.armor_id))
            else:
                self._rate_est.update(float(now), float(self._lead_state["phase"]))
        gate_rate = float(self._rate_est.rate if self._rate_est.ready
                          else self._lead_state["omega"])
        if self.static_gate_omega is not None:
            if self.gate_dwell_s > 0.0:
                low = abs(gate_rate) < self.static_gate_omega
                if low and self._gate_low_since is None:
                    self._gate_low_since = float(now)
                elif not low:
                    self._gate_low_since = None
                close = (self._gate_low_since is not None
                         and float(now) - self._gate_low_since >= self.gate_dwell_s)
            else:
                close = abs(gate_rate) < self.static_gate_omega
            if close:
                delta = np.array([0.0, 0.0, 0.0, delta[3]])  # keep the trigger, drop the correction
        hit_point = np.asarray(held.position, dtype=float) + lead + delta[:3]
        solution = self.solver.solve(hit_point, float(bullet_speed_mps or self.bullet_speed_mps))
        if solution.valid:
            self._last_aim = (float(solution.yaw), float(solution.pitch), float(solution.flight_time))
        else:
            # goal §24's fallback: the ballistic solver *refused* this geometry (closer than its 0.30 m
            # minimum, out of range, or unreachable at this muzzle speed).  There is no aim to fly, so the
            # command holds the last valid reference and the trigger is disabled -- the fire gate already
            # blocks a non-finite aim error, but nothing downstream inspects `reason`
            # (deployment/autoaim_loop.py only logs it), so passing the refused solution through would
            # command pitch = 0.0 and slew the gimbal to horizontal.  Measured 2026-09-26: 1.7 % of the
            # twin's training env-steps sit inside 0.30 m (5.4 % in the point-blank bucket, 7.9 % in the
            # near bucket), so this is not a corner case the robot never sees.
            held_aim = self._last_aim if self._last_aim is not None else (float(yaw), float(pitch), 0.0)
            return RlCommand(delta[:3], held_aim[0], held_aim[1], held_aim[2], False, True, obs,
                             solution.reason, hit_point=np.asarray(hit_point, dtype=float))
        aim_error_deg = math.degrees(math.acos(float(np.clip(
            math.cos(pitch) * math.cos(solution.pitch) * math.cos(solution.yaw - yaw)
            + math.sin(pitch) * math.sin(solution.pitch), -1.0, 1.0)))) if solution.valid else math.nan
        fire = self.safety.filter_fire(bool(logit > 0.0), self.dt, tracking=tracking, fresh=fresh,
                                       aim_error_deg=aim_error_deg,
                                       # raw age on purpose: obs[7] is clipped to max_age_s, so it can
                                       # never exceed a limit expressed *above* that ceiling
                                       measurement_age_s=float(raw_age))
        # The observation's `prev_fire_logit` channel carries the *policy's own decision*, not whether the
        # safety layer granted it: training feeds `GaussianBernoulli.mode()/sample()`, i.e. a 0/1 value
        # derived from the logit, and `HitPointAction.from_vector` passes it through untouched.  This line
        # used to store `-1.0` when the trigger was off (and `-1.0` also when the *safety layer* blocked a
        # requested shot), i.e. a value the policy never saw plus the wrong meaning -- the same "one channel,
        # two meanings" family as the `valid`/`confidence` incident.  Measured 2026-09-26 on the delivered
        # arm: feeding +/-1 instead of 0/1 changes nothing on the twin's rows (0.668/0.360/0.371/0.401 at
        # spin 0/5/10/20, shots identical), because the actor's logit is almost always positive; the fix is
        # for the contract, and it matters exactly when the gate or the safety layer is holding the trigger.
        self.previous_action = np.array([delta[0], delta[1], delta[2],
                                         1.0 if logit > 0.0 else 0.0])
        cmd_yaw = float(solution.yaw) + self.aim_bias_yaw_rad
        cmd_pitch = float(solution.pitch) + self.aim_bias_pitch_rad
        return RlCommand(delta[:3], cmd_yaw, cmd_pitch,
                         float(solution.flight_time), bool(fire), True, obs,
                         "ok" if solution.valid else solution.reason,
                         hit_point=np.asarray(hit_point, dtype=float))


def command_to_shadow_fields(now: float, sample: PlateSample | None, command: RlCommand,
                             traditional_yaw: float, traditional_pitch: float,
                             traditional_fire: bool) -> dict:
    """Map one :class:`RlCommand` onto the fields `deployment.shadow_mode.ShadowRecord` wants (§27)."""

    p = np.zeros(3) if sample is None else np.asarray(sample.position, dtype=float)
    hit = getattr(command, "hit_point", None)
    if hit is None:
        # fall back to the commanded direction at the measured range, so a caller that predates the
        # hit_point field still logs a real point instead of a silent zero
        rng = float(np.linalg.norm(p)) if sample is not None else float("nan")
        hit = np.array([rng * math.cos(command.pitch_ref) * math.cos(command.yaw_ref),
                        rng * math.cos(command.pitch_ref) * math.sin(command.yaw_ref),
                        rng * math.sin(command.pitch_ref)]) if np.isfinite(rng) else None
    hit = (np.zeros(3) * np.nan) if hit is None else np.asarray(hit, dtype=float)
    return {
        "t": float(now), "pnp_x": float(p[0]), "pnp_y": float(p[1]), "pnp_z": float(p[2]),
        "pnp_armor_yaw": 0.0 if sample is None else float(sample.armor_yaw),
        "pnp_confidence": 0.0 if sample is None else float(sample.confidence),
        "pnp_age_s": float(command.obs[7]) * 0.2,      # field 7 is age/0.2
        "traditional_yaw": float(traditional_yaw), "traditional_pitch": float(traditional_pitch),
        "rl_yaw": float(command.yaw_ref), "rl_pitch": float(command.pitch_ref),
        "rl_dx": float(command.delta[0]), "rl_dy": float(command.delta[1]),
        "rl_dz": float(command.delta[2]), "rl_fire": bool(command.fire),
        "traditional_fire": bool(traditional_fire),
        "rl_hit_x": float(hit[0]), "rl_hit_y": float(hit[1]), "rl_hit_z": float(hit[2]),
    }


class PositionSanity:
    """Catch an upstream that publishes unit directions where the contract wants metres.

    `track_to_sample` derives the observation confidence from `1 - |position| / 12`, i.e. it assumes the
    track's position is metric.  If a pipeline instead forwards the RMCS `control_direction` (a normalised
    world direction), every sample lands at |p| ~ 1 and the actor is told the target is 1 m away regardless
    of the truth -- the same defect that made an earlier offline replay meaningless
    (``tests/test_replay_geometry.py``).

    A single sample cannot discriminate (a real target at ~1 m has |p| ~ 1 too), so the test is
    distributional: over a window, a metric range varies while a direction sits at exactly 1.000.
    """

    def __init__(self, window: int = 64, tolerance: float = 1e-3, fraction: float = 0.95) -> None:
        self.window = int(window)
        self.tolerance = float(tolerance)
        self.fraction = float(fraction)
        self._mags: list[float] = []

    def observe(self, position) -> None:
        norm = float(np.linalg.norm(np.asarray(position, dtype=float)))
        if not np.isfinite(norm):
            return
        self._mags.append(norm)
        if len(self._mags) > self.window:
            self._mags.pop(0)
        if len(self._mags) < self.window:
            return
        unit = sum(1 for m in self._mags if abs(m - 1.0) < self.tolerance) / len(self._mags)
        if unit >= self.fraction:
            raise ValueError(
                f"{unit:.0%} of the last {len(self._mags)} positions have |p| = 1.000: this stream looks "
                f"like unit DIRECTIONS, not metric positions.  The observation needs metres (the confidence "
                f"term is 1 - |p|/12); forward the PnP position, or scale the direction by a range the "
                f"upstream knows (docs/AUTOAIM_NJUST_INTERFACE.md section 1b)")


def track_to_sample(track, now: float, hold_s: float = 0.25) -> PlateSample | None:
    """Adapt one plate track from the NUC pipeline (`sim2real/autoaim_pipeline.PlateTrack`) to a sample.

    Returns ``None`` when the track is not currently visible, which is what the bridge wants on a tick
    with no new frame.  Raises a *clear* error when the track does not carry the armour yaw: the
    pipeline's `solvePnP` already computes it (`rvec`) and currently throws it away, and the actor
    cannot place the ring centre without it -- fabricating a value here would silently change the
    observation contract (see `docs/DEPLOY_CONTRACT_20260924.md`).
    """

    if track is None:
        return None
    age = float(getattr(track, "age", 0.0) or 0.0) + max(float(now) - float(track.stamp), 0.0)
    if not bool(getattr(track, "seen", False)) or age > float(hold_s):
        return None
    if not hasattr(track, "armor_yaw"):
        raise AttributeError(
            "PlateTrack has no `armor_yaw`; keep the rotation from cv2.solvePnP (rvec -> Rodrigues -> "
            "plate normal yaw) before feeding the actor (docs/DEPLOY_CONTRACT_20260924.md)")
    confidence = float(getattr(track, "confidence", 0.0) or 0.0)
    if confidence <= 0.0:
        # the training contract's confidence is the range proxy, not the detector score; the pipeline
        # can compute it from the same range the actor sees
        position = np.asarray(track.position, dtype=float)
        confidence = float(np.clip(1.0 - float(np.linalg.norm(position)) / 12.0, 0.05, 0.99))
    return PlateSample(np.asarray(track.position, dtype=float), float(track.armor_yaw), confidence,
                       float(now) - age)
