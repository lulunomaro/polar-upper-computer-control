"""Deployment runtime example (goal §25/§26/§37): the exported actor, decoupled from the camera.

The robot runs three rates that must not be coupled:

    camera 60-100 Hz      -> PnPObservation        (may be stale, may drop out)
    RL     100-200 Hz     -> future hit point + fire
    PID    500-1000+ Hz   -> torque

This module is the reference "how the NUC runs it": it keeps the GRU hidden state between calls,
builds the observation with the *same* :class:`ObservationBuilder` the training environment uses
(goal §3: one implementation, training and deployment), and when no new vision frame has arrived it
does not block: ``measurement_age`` grows and the GRU coasts on its memory (goal §26/§34).

    python deployment/onnx_runtime.py --onnx exports/actor_v9_s7.onnx --seconds 0.5

The numbers it prints are a wiring check, not a benchmark.  Nothing here sends CAN frames: the
action is passed through :class:`deployment.safety.SafetyWrapper` and logged instead (goal §24).
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
import sys

import numpy as np

THIS = Path(__file__).resolve()
ROOT = THIS.parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.interfaces import GimbalObservation, PnPObservation, ShooterObservation  # noqa: E402
from common.observations.builder import ObservationBuilder                          # noqa: E402
from deployment.safety import SafetyWrapper, load_limits                           # noqa: E402


@dataclass(frozen=True)
class ActorMeta:
    obs_dim: int = 21
    hidden_size: int = 128
    max_correction_m: float = 0.5
    base_lead: str = ""

    def verify_base(self, requested: str, *, stream=None) -> bool:
        """Refuse to run the actor on a base its sidecar does not name (goal 0.15 / deployment side).

        The actor emits a residual on top of the analytic base, so the base is part of the task.  A sidecar
        written before 2026-09-25 records none: warn (the caller may still be right) but never assert.
        """

        import sys as _sys

        stream = _sys.stdout if stream is None else stream
        if not self.base_lead:
            print("[deploy] the ONNX sidecar records no base_lead (pre-2026-09-25 export): the bridge's "
                  f"{requested!r} cannot be verified against the artefact", file=stream)
            return False
        if self.base_lead != requested:
            raise ValueError(
                f"the actor was exported for base_lead={self.base_lead!r} but the bridge was built with "
                f"{requested!r}: the correction is a residual on that base, so this would run a different "
                f"task on the robot")
        print(f"[deploy] base_lead {self.base_lead!r} matches the ONNX sidecar", file=stream)
        return True

    @staticmethod
    def load(onnx_path: Path) -> "ActorMeta":
        meta_path = onnx_path.with_suffix(".json")
        if not meta_path.exists():
            return ActorMeta()
        payload = json.loads(meta_path.read_text(encoding="utf8"))
        # ``obs_dim`` *is* the contract version.  Defaulting it to today's 21 is how a future 22-wide
        # artefact would be read as the old contract; B1_DESIGN_20260924 section 2 lists closing that
        # hole as the thing to do before the switch, and a sidecar without the field predates the
        # machine-readable contract, so its width cannot be assumed.  (``hidden_size`` may stay
        # defaulted: a wrong value there fails loudly at session load, it does not change the width.)
        if "obs_dim" not in payload:
            raise ValueError(f"{meta_path.name} has no obs_dim: this artefact predates the "
                             f"machine-readable contract, so its observation width cannot be assumed")
        clip = payload.get("normalization", {}).get("clip")
        note = str(payload.get("action_note", ""))
        max_correction = 0.5
        if "clamped to" in note:
            try:
                max_correction = float(note.split("clamped to")[1].split("m")[0].strip(" +/-"))
            except (IndexError, ValueError):
                pass
        del clip
        return ActorMeta(obs_dim=int(payload["obs_dim"]),
                         hidden_size=int(payload.get("hidden_size", 128)),
                         max_correction_m=max_correction,
                         base_lead=str(payload.get("base_lead", "")))


class OnnxActorRuntime:
    """``(obs, hidden) -> (correction, fire)`` with the hidden state kept between calls (goal §25)."""

    def __init__(self, onnx_path: str | Path, provider: str = "CPUExecutionProvider") -> None:
        import onnxruntime as ort

        self.path = Path(onnx_path)
        self.meta = ActorMeta.load(self.path)
        self.session = ort.InferenceSession(str(self.path), providers=[provider])
        self.inputs = {i.name for i in self.session.get_inputs()}
        self.reset()

    def reset(self) -> None:
        self.hidden = np.zeros((1, 1, self.meta.hidden_size), np.float32)
        self.steps = 0

    @property
    def carries_hidden_state(self) -> bool:
        return "hidden_in" in self.inputs

    def act(self, obs: np.ndarray) -> tuple[np.ndarray, float]:
        """One RL tick.  ``obs`` is the shared builder's output (21 floats)."""

        obs = np.asarray(obs, dtype=np.float32).reshape(1, -1)
        if obs.shape[1] != self.meta.obs_dim:
            raise ValueError(f"expected obs_dim={self.meta.obs_dim}, got {obs.shape[1]}")
        feed = {"obs": obs}
        if self.carries_hidden_state:
            feed["hidden_in"] = self.hidden
        out = self.session.run(None, feed)
        mean, logit = np.asarray(out[0])[0], float(np.asarray(out[1])[0])
        if self.carries_hidden_state:
            self.hidden = np.asarray(out[2], dtype=np.float32)
        self.steps += 1
        return mean, logit


class RateDecoupledRunner:
    """Drives the three rates and reports how the policy copes with stale frames."""

    def __init__(self, policy: OnnxActorRuntime, builder: ObservationBuilder | None = None,
                 safety: SafetyWrapper | None = None) -> None:
        self.policy = policy
        self.builder = builder or ObservationBuilder()
        self.safety = safety or SafetyWrapper(load_limits())
        self.previous_action = [0.0, 0.0, 0.0, -1.0]

    def run(self, seconds: float, camera_hz: float = 60.0, rl_hz: float = 100.0,
            pid_hz: float = 1000.0, aim_error_deg: float = 0.5,
            vision_latency_s: float = 0.03) -> dict:
        dt_rl = 1.0 / rl_hz
        rl_ticks = int(round(seconds * rl_hz))
        frames_due = 0
        stale_ticks = 0
        last_frame_t = -1e9
        age_seen: list[float] = []
        valid_seen: list[float] = []
        conf_fresh: list[float] = []
        conf_stale: list[float] = []
        corrections: list[float] = []
        fires = 0
        for k in range(rl_ticks):
            t = (k + 1) * dt_rl
            # a camera frame is "due" when the camera's own period boundary is crossed, not when
            # 1/hz has elapsed since the last one -- the latter drifts and over-counts
            # the very first tick must count as a frame: with `last_frame_t = -inf` the observation
            # age reached its 0.25 s clip on tick 0, so `measurement_age` read 1.25 (normalised) before
            # any camera frame had even been due
            new_frame = frames_due == 0 or int(t * camera_hz + 1e-9) > frames_due
            if new_frame:
                last_frame_t = t
                frames_due += 1
            else:
                stale_ticks += 1
            # The observation contract the actor was trained on (`ChainVecEnv._obs`): a frame that
            # just arrived is `target_valid=True` with the range-derived confidence, a held frame is
            # `target_valid=False` with confidence 0 and an age that keeps growing.  Feeding
            # `target_valid=True` on every tick (what this runtime used to do) tells the actor its
            # data is fresher than it is, and `confidence=0.9` is a constant the actor never saw
            # (the training contract is clamp(1 - range/12, 0.05, 0.99), ~0.75 at 3 m).
            # Measured on the MuJoCo harness, whose version of this defect cost 8 hits per 6 s row
            # (see evaluation/reports/OBS_CONTRACT_FIX_20260923.md).
            capture_t = (t - vision_latency_s) if new_frame else last_frame_t
            range_m = float(np.linalg.norm([3.0, 0.2, 0.35]))
            confidence = (float(np.clip(1.0 - range_m / 12.0, 0.05, 0.99)) if new_frame else 0.0)
            pnp = PnPObservation(timestamp=capture_t, target_valid=bool(new_frame), target_id=1,
                                 armor_id=0, x=3.0, y=0.2, z=0.35, armor_yaw=0.1,
                                 confidence=confidence)
            obs = self.builder.build(
                pnp,
                GimbalObservation(timestamp=t, yaw=0.0, pitch=0.0, yaw_velocity=0.0,
                                  pitch_velocity=0.0, imu_yaw_rate=0.0, imu_pitch_rate=0.0),
                ShooterObservation(25.0, 0.01), now=t, dt=dt_rl,
                previous_action=self.previous_action, age_s=max(0.0, t - capture_t))
            mean, logit = self.policy.act(obs)
            action, info = self.safety.filter_action(np.concatenate([mean, [logit]]))
            requested = bool(action[3] > 0.0)
            fire = self.safety.filter_fire(requested, dt_rl, tracking=True, fresh=new_frame,
                                           aim_error_deg=aim_error_deg,
                                           # the raw age, not obs[7]: the observation saturates at the
                                           # training ceiling (0.12 s), so a saturated value could never
                                           # trip a limit that is supposed to fire *past* that ceiling
                                           measurement_age_s=float(t - capture_t))
            if info["fallback"]:
                fire = False
            corrections.append(float(np.linalg.norm(action[:3])))
            fires += int(fire)
            self.previous_action = [float(action[0]), float(action[1]), float(action[2]),
                                    1.0 if fire else -1.0]
            age_seen.append(float(obs[7]))          # measurement_age is field 7 of the shared layout
            valid_seen.append(float(obs[6]))
            (conf_fresh if new_frame else conf_stale).append(float(obs[5]))
        return {
            "seconds": seconds,
            "rl_ticks": rl_ticks,
            "camera_frames": frames_due,
            "stale_ticks": stale_ticks,
            "pid_ticks": int(round(seconds * pid_hz)),
            "measurement_age_min": float(np.min(age_seen)) if age_seen else math.nan,
            "measurement_age_max": float(np.max(age_seen)) if age_seen else math.nan,
            # contract channels (goal §3): `valid` must follow *frame arrival*, not sample freshness,
            # and `confidence` must be the range-derived number the actor was trained with
            "valid_rate": float(np.mean(valid_seen)) if valid_seen else math.nan,
            "confidence_fresh_mean": float(np.mean(conf_fresh)) if conf_fresh else math.nan,
            "confidence_stale_mean": float(np.mean(conf_stale)) if conf_stale else math.nan,
            "mean_correction_m": float(np.mean(corrections)) if corrections else math.nan,
            "fire_ticks": fires,
        }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", default=str(ROOT / "exports" / "actor.onnx"))
    ap.add_argument("--seconds", type=float, default=0.5)
    ap.add_argument("--camera_hz", type=float, default=60.0)
    ap.add_argument("--rl_hz", type=float, default=100.0)
    ap.add_argument("--pid_hz", type=float, default=1000.0)
    ap.add_argument("--out", default=None,
                    help="write the run's statistics as JSON so the runtime's behaviour is part of the "
                         "delivery record instead of a console line nobody keeps")
    args = ap.parse_args(argv)
    policy = OnnxActorRuntime(args.onnx)
    runner = RateDecoupledRunner(policy)
    stats = runner.run(args.seconds, args.camera_hz, args.rl_hz, args.pid_hz)
    print(f"[runtime] onnx={Path(args.onnx).name} hidden={policy.meta.hidden_size} "
          f"carries_hidden={policy.carries_hidden_state}")
    for key, value in stats.items():
        print(f"[runtime] {key:22s} {value}")
    if args.out:
        payload = {"checkpoint": "exports/actor.onnx", "onnx": Path(args.onnx).name,
                   "obs_dim": int(policy.meta.obs_dim), "carries_hidden": bool(policy.carries_hidden_state),
                   "camera_hz": float(args.camera_hz), "rl_hz": float(args.rl_hz),
                   **{k: (float(v) if isinstance(v, (int, float)) else v) for k, v in stats.items()}}
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf8")
        print(f"[runtime] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
