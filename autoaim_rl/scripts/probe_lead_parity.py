"""Does the deployment bridge rebuild the *same* ``ring_track`` base the actor trained on?

The actor emits a correction on top of an analytic lead, so the lead is part of the task.  The twin
builds it in ``ChainVecEnv._base_lead`` and the bridge rebuilds it in ``PnpActorBridge._lead`` from
measurements only.  Both keep a phase/omega tracker and both tick at the control rate while frames
arrive at the camera rate, but the update rules are not the same:

* twin, every tick: ``dphase = phase - coasted_phase`` then ``omega = 0.5 * omega + 0.5 * dphase/dt``
  with ``dt`` measured from the last *fresh* frame;
* bridge, every tick: same EMA shape, but ``dt`` is measured from the previous *tick* and the phase
  reference is refreshed every tick, so on a held tick it divides zero phase motion by one tick.

This replays one recorded stream through both implementations and reports how far apart the two omegas
and the two lead vectors are.  No policy is involved.

    python scripts/probe_lead_parity.py
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import torch                                                              # noqa: E402

from deployment.pnp_bridge import PlateSample, PnpActorBridge             # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv        # noqa: E402


def record(spin: float, steps: int, num_envs: int, seed: int) -> dict:
    """One stream: (t, meas[4], fresh) per step, from a single environment."""

    env = ChainVecEnv(num_envs=num_envs,
                      cfg=ChainVecCfg(spin_rad_s=(spin, spin), base_lead="ring_track",
                                      # one episode longer than the window: an episode boundary in the
                                      # middle of the recording resets `env.t` to 0 and would show up as
                                      # a 4 m "divergence" that is purely an artefact of the harness
                                      spin_flip_per_s=0.0, episode_seconds=(steps + 50) * 0.01),
                      seed=seed, device="cpu")
    env.reset()
    action = np.zeros((num_envs, 4), np.float32)
    times, meas, fresh = [], [], []
    for _ in range(steps):
        env.step(action)
        times.append(float(env.t))
        meas.append(env.meas.detach().cpu().numpy().copy())
        fresh.append(env.meas_valid.detach().cpu().numpy().copy())
    return {"t": times, "meas": meas, "fresh": fresh}


def twin_lead(stream: dict, num_envs: int, flight: float):
    env = ChainVecEnv(num_envs=num_envs,
                      cfg=ChainVecCfg(spin_rad_s=(10.0, 10.0), base_lead="ring_track",
                                      spin_flip_per_s=0.0),
                      seed=0, device="cpu")
    env.reset()
    leads, omegas = [], []
    for t, row, valid in zip(stream["t"], stream["meas"], stream["fresh"]):
        env.t = torch.full((num_envs,), float(t))
        env.meas = torch.as_tensor(row)
        env.meas_valid = torch.as_tensor(valid)
        lead = env._base_lead(torch.full((num_envs, 1), float(flight)))
        leads.append(lead.detach().cpu().numpy().copy())
        omegas.append(env.trk_omega.detach().cpu().numpy().copy())
    return np.array(leads), np.array(omegas)


def bridge_lead(stream: dict, num_envs: int, flight: float):
    # a stub policy: this probe never runs the actor, it only replays the base-lead reconstruction
    bridge = PnpActorBridge(policy_fn=lambda obs, hidden: (np.zeros(3), 0.0, hidden),
                            base_lead="ring_track")
    leads, omegas = [], []
    held = None
    for t, row, valid in zip(stream["t"], stream["meas"], stream["fresh"]):
        for e in range(num_envs):
            if bool(valid[e]):
                held = PlateSample(position=np.asarray(row[e, :3], dtype=float),
                                   armor_yaw=float(row[e, 3]), confidence=1.0, capture_t=float(t))
        if held is None:
            leads.append(np.zeros((num_envs, 3)))
            omegas.append(np.zeros(num_envs))
            continue
        lead = bridge._lead(held, float(t), float(flight), fresh=bool(valid[0]))
        # the single-tracker bridge models one target; broadcast so the arrays line up
        leads.append(np.tile(np.asarray(lead, dtype=float), (num_envs, 1)))
        omegas.append(np.full(num_envs, float(bridge._lead_state["omega"])))
    return np.array(leads), np.array(omegas)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--spin", type=float, default=10.0)
    ap.add_argument("--steps", type=int, default=300)
    ap.add_argument("--envs", type=int, default=1)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--flight", type=float, default=0.2, help="seconds; ~5 m at 25 m/s")
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                         / "lead_parity.json"))
    args = ap.parse_args(argv)
    stream = record(args.spin, args.steps, args.envs, args.seed)
    twin_l, twin_w = twin_lead(stream, args.envs, args.flight)
    bridge_l, bridge_w = bridge_lead(stream, args.envs, args.flight)
    dw_all = np.abs(twin_w[:, 0] - bridge_w[:, 0])
    dl_all = np.linalg.norm(twin_l[:, 0, :] - bridge_l[:, 0, :], axis=-1)
    # Tick 1 is excluded on purpose: the twin's tracker starts its phase at 0.0 and divides the
    # absolute phase by its 1 ms floor on the first frame, so its first rate (and therefore the first
    # lead) is meaningless.  The bridge starts that tick at zero rate instead of copying the artefact.
    dw, dl = dw_all[1:], dl_all[1:]
    report = {
        "spin_rad_s": args.spin,
        "steps": args.steps,
        "flight_s": args.flight,
        "note": "tick 1 excluded (see the comment in main); the stream has no spin reversals",
        "omega_abs_diff": {"p50": float(np.median(dw)), "p90": float(np.percentile(dw, 90)),
                           "max": float(dw.max())},
        "lead_diff_m": {"p50": float(np.median(dl)), "p90": float(np.percentile(dl, 90)),
                        "max": float(dl.max())},
        "first_tick_only": {"omega_abs_diff": float(dw_all[0]), "lead_diff_m": float(dl_all[0])},
        "twin_omega": {"p50": float(np.median(np.abs(twin_w[:, 0]))),
                       "p90": float(np.percentile(np.abs(twin_w[:, 0]), 90))},
        "bridge_omega": {"p50": float(np.median(np.abs(bridge_w[:, 0]))),
                         "p90": float(np.percentile(np.abs(bridge_w[:, 0]), 90))},
    }
    print(json.dumps(report, indent=2))
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[probe] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
