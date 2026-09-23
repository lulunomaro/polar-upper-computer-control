"""Why does the 'PnP dropout 10%' row read +0.389 between the twin and MuJoCo?

The acceptance table's biggest engine gap is that row (twin 0.445 / MuJoCo 0.056).  Before blaming
the policy, measure the two engines separately on the same axes: shots fired, hits, hit rate, and
how much of the stream was actually dropped.  A gap can come from (a) the policy being worse in the
other engine, (b) the two engines dropping different fractions of the stream, or (c) the deployment
fire gate treating an aged measurement differently on each side.  The counters below separate them.

    python scripts/diag_dropout_row.py --checkpoint checkpoints/best_actor.pt \
        --onnx exports/actor.onnx --base_lead ring_track
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from final_comparison import rl_action_fn                                   # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv          # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic              # noqa: E402
from simsim_mujoco.sim2sim_eval import BaselinePolicy, OnnxPolicy, run_scenario  # noqa: E402


class ZeroDeltaOnnxPolicy(OnnxPolicy):
    """The exported actor with its *trigger kept* and its hit-point correction forced to zero.

    Separates "the learned trigger fires at bad moments" from "the learned correction is wrong"
    when one row collapses in the other engine (goal §22).
    """

    def __call__(self, obs: np.ndarray, valid: bool):  # type: ignore[override]
        _delta, fire = super().__call__(obs, valid)
        return np.zeros(3), fire


def load_policy(path: str) -> RecurrentActorCritic:
    payload = torch.load(path, map_location="cpu", weights_only=False)
    policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
    policy.load_state_dict(payload["policy"])
    return policy.eval()


def twin_stats(policy, spin: float, dropout_p: float, base_lead: str,
               steps: int = 200, num_envs: int = 128, seeds=(1, 2, 3)) -> dict:
    out = []
    for seed in seeds:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin), dropout_p=dropout_p,
                          episode_seconds=steps / ChainVecCfg().control_hz, base_lead=base_lead)
        env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
        env.reset()
        fn = rl_action_fn(policy, memory=True)
        info: dict = {}
        for _ in range(steps):
            _, _, _, _, _, info = env.step(fn(env))
        out.append(info)
    keys = ("shots", "hits", "hit_rate", "measurement_valid_rate", "fire_while_invalid")
    return {k: float(np.mean([float(r[k]) for r in out])) for k in keys if k in out[0]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    ap.add_argument("--onnx", default=str(ROOT / "exports" / "actor.onnx"))
    ap.add_argument("--base_lead", default="ring_track")
    ap.add_argument("--spin", type=float, default=10.0)
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--stale_hold_s", type=float, default=None,
                    help="goal 24 fallback: hold the current aim and disable fire once the newest "
                         "frame is older than this (seconds); off when omitted")
    args = ap.parse_args(argv)
    policy = load_policy(args.checkpoint)
    print(f"spin={args.spin:g} rad/s  base_lead={args.base_lead}  mujoco_seconds={args.seconds:g}")
    print(f"{'engine':8s} {'dropout':>8s} {'shots':>7s} {'hits':>6s} {'hit_rate':>9s} "
          f"{'dropped':>8s} {'valid':>7s} {'fire_invalid':>12s}")
    for dropout in (0.02, 0.10):
        t = twin_stats(policy, args.spin, dropout, args.base_lead)
        print(f"{'twin':8s} {dropout:8.2f} {t.get('shots', float('nan')):7.2f} "
              f"{t.get('hits', float('nan')):6.2f} {t.get('hit_rate', float('nan')):9.3f} "
              f"{float('nan'):8.2f} {t.get('measurement_valid_rate', float('nan')):7.3f} "
              f"{t.get('fire_while_invalid', float('nan')):12.3f}")
        for label, pol in (("mujoco", OnnxPolicy(args.onnx)),
                           ("mujoco-zd0", ZeroDeltaOnnxPolicy(args.onnx)),
                           ("mujoco-d0", BaselinePolicy())):
            r = run_scenario(args.spin, pol, seconds=args.seconds, camera_hz=30.0,
                             base_lead=args.base_lead, dropout_p=dropout,
                             stale_hold_s=args.stale_hold_s)
            seen, dropped = r["frames_seen"], r["frames_dropped"]
            frac = dropped / seen if seen else 0.0
            print(f"{label:8s} {dropout:8.2f} {r['shots']:7d} {r['hits']:6d} "
                  f"{r['hit_rate']:9.3f} {frac:8.3f} {1.0 - frac:7.3f} {'-':>12s}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
