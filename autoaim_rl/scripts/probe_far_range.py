"""Where does the twin's own sensor model stop seeing the plate? (probe, no files written)

`common/measurement_model.py` gates a detection on the plate being inside `MAX_PLATE_RANGE_M` (12 m), and
the section 23 far axis is exactly 8-12 m.  This walks the range and reports both the frame-validity rate
the model produces and the delivered policy's hit rate, so the axis can be read against the sensor spec
rather than against the policy alone.

Measured 2026-09-26 (delivered checkpoint, 128 envs, 200 steps, `regime` gate on):

    range    valid_rate  hit_rate  shots/ep
      4.0        0.335      0.456     14.05
      6.0        0.335      0.477     15.24
      8.0        0.335      0.343     15.32
     10.0        0.335      0.290     14.20
     11.5        0.335      0.242     13.20
     12.5        0.000      0.000      0.00   <- MAX_PLATE_RANGE_M = 12.0: a hard cliff, no frames at all
     14.0        0.000      0.000      0.00

Inside the axis the degradation is monotone with range (0.343 at 8 m against 0.242 at 11.5 m) and the
frame-validity rate is range-independent (0.335 = the 30 Hz camera over a 100 Hz loop) -- so the far axis
is not a model cliff, but its upper edge *is* the model's detection limit.  Anything a real distance
source reports beyond 12 m is outside the model the policy was trained and scored in.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT, ROOT / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import torch
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv
from policies.networks import NetworkCfg, RecurrentActorCritic


def main() -> int:
    payload = torch.load(ROOT / "checkpoints" / "best_actor.pt", map_location="cpu", weights_only=False)
    policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
    policy.load_state_dict(payload["policy"])
    policy.eval()
    print(f"{'range':>12} {'valid_rate':>10} {'hit_rate':>9} {'shots/ep':>9} {'age_p95?':>9}")
    for distance in (4.0, 6.0, 8.0, 10.0, 11.5, 12.5, 14.0):
        cfg = ChainVecCfg(base_lead="ring_track", near_frac=0.0, far_frac=0.0,
                          distance_m=(distance, distance), static_gate_omega=0.5,
                          static_gate_dwell_s=0.2, static_gate_estimator="id")
        env = ChainVecEnv(num_envs=128, cfg=cfg, seed=5, device="cpu")
        env.reset()
        hidden = policy.initial_hidden(env.num_envs, env.device)
        info = {}
        for _ in range(200):
            obs = torch.as_tensor(env._obs(), device=env.device, dtype=torch.float32)
            critic = torch.as_tensor(env._critic_obs(obs), device=env.device, dtype=torch.float32)
            with torch.no_grad():
                action, _, _, hidden = policy.act(obs, critic, hidden, deterministic=True)
            _, _, _, terminated, truncated, info = env.step(action.cpu().numpy())
            done = torch.as_tensor(terminated | truncated, device=env.device, dtype=torch.float32)
            keep = (1.0 - done).reshape(1, -1, 1)
            hidden = (hidden[0] * keep, hidden[1] * keep)
        print(f"{distance:12.1f} {info['measurement_valid_rate']:10.3f} {info['hit_rate']:9.3f} "
              f"{info['shots']:9.2f} {info['gate_closed_rate']:9.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
