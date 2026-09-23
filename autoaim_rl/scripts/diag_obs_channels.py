"""Which observation channel carries the twin/MuJoCo shift? (goal §22, fire-channel follow-up)

`diag_fire_logit.py` showed the *same weights* produce a fire logit of +8.8 (median) inside the
training environment and +0.03 inside the MuJoCo harness -- so the actor is looking at two different
input distributions and the fire channel is where it shows first.  This script runs the same policy
in both engines on the same scene and compares the 21-dim actor observation channel by channel.

    python scripts/diag_obs_channels.py --onnx exports/actor.onnx --spin 10

Channels (train/deploy contract, `common/observations/builder.py`):
  0-2  measurement xyz / pos_scale      3-4  sin/cos(armor_yaw)     5  confidence
  6    target_valid                     7    age / age_scale        8-9  yaw, pitch
  10-11 yaw/pitch rate                  12-13 imu yaw/pitch rate   14  bullet speed
  15   fire delay                       16   dt                     17-20 previous action
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv          # noqa: E402
from simsim_mujoco.sim2sim_eval import OnnxPolicy, run_scenario             # noqa: E402

CHANNELS = [
    "meas_x", "meas_y", "meas_z", "sin_yaw", "cos_yaw", "confidence", "valid",
    "age", "yaw", "pitch", "yaw_rate", "pitch_rate", "imu_yaw_rate", "imu_pitch_rate",
    "bullet_speed", "fire_delay", "dt", "prev_dx", "prev_dy", "prev_dz", "prev_fire",
]


class RecordingOnnxPolicy(OnnxPolicy):
    def __init__(self, path) -> None:
        super().__init__(path)
        self.logits: list[float] = []

    def __call__(self, obs, valid):  # type: ignore[override]
        mean, logit, self.hidden = self.session.run(
            None, {"obs": obs.reshape(1, -1).astype(np.float32), "hidden_in": self.hidden})
        self.logits.append(float(logit[0]))
        delta = np.clip(mean[0], -self.max_correction, self.max_correction)
        return delta, bool(logit[0] > 0.0 and valid)


def twin_obs(onnx: str, spin: float, steps: int = 300, base_lead: str = "ring_track",
             seed: int = 1) -> np.ndarray:
    import onnxruntime as ort

    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(onnx, sess_options=options, providers=["CPUExecutionProvider"])
    hidden = np.zeros((1, 1, 128), np.float32)
    cfg = ChainVecCfg(spin_rad_s=(spin, spin), episode_seconds=steps / ChainVecCfg().control_hz,
                      base_lead=base_lead)
    env = ChainVecEnv(num_envs=1, cfg=cfg, seed=seed, device="cpu")
    env.reset()
    rows = []
    for _ in range(steps):
        obs = np.asarray(env._obs(), dtype=np.float32)
        rows.append(obs[0].copy())
        mean, logit, hidden = session.run(None, {"obs": obs, "hidden_in": hidden})
        action = np.zeros((1, 4), dtype=np.float32)
        action[0, :3] = np.clip(mean[0], -0.5, 0.5)
        action[0, 3] = 1.0 if logit[0] > 0.0 else -1.0
        env.step(action)
    return np.asarray(rows)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", default=str(ROOT / "exports" / "actor.onnx"))
    ap.add_argument("--spin", type=float, default=10.0)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--base_lead", default="ring_track")
    args = ap.parse_args(argv)
    twin = twin_obs(args.onnx, args.spin, base_lead=args.base_lead)
    policy = RecordingOnnxPolicy(args.onnx)
    log: list = []
    run = run_scenario(args.spin, policy, seconds=args.seconds, camera_hz=30.0,
                       base_lead=args.base_lead, obs_log=log)
    mj = np.asarray(log, dtype=float)
    print(f"onnx={Path(args.onnx).name} spin={args.spin:g} base={args.base_lead} "
          f"twin_steps={len(twin)} mujoco_steps={len(mj)} "
          f"mujoco shots={run['shots']} hits={run['hits']}")
    print(f"{'ch':4s} {'name':16s} {'twin mean':>10s} {'mujoco mean':>11s} {'delta':>8s} "
          f"{'twin p05':>9s} {'twin p95':>9s} {'mj p05':>8s} {'mj p95':>8s}")
    for i, name in enumerate(CHANNELS):
        t, m = twin[:, i], mj[:, i]
        print(f"{i:4d} {name:16s} {t.mean():10.3f} {m.mean():11.3f} {m.mean() - t.mean():8.3f} "
              f"{np.percentile(t, 5):9.3f} {np.percentile(t, 95):9.3f} "
              f"{np.percentile(m, 5):8.3f} {np.percentile(m, 95):8.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
