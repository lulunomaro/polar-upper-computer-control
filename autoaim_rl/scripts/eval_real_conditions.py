"""Score the policy under the conditions the *real* 2026-09-23 NUC logs measured.

Source: `analysis/NEAR_FAST_20260923.md` on `origin/main` (the NUC's near/fast loss-of-lock rounds):

* camera 80 fps (deployed profile), vision latency **median 15.6 ms / p95 18.9 ms** (exposure -> processed);
* **valid 2-D observation rate 36 %** in the powered round (608 of 1709 frames with output active) and
  **72 %** in the margin-20 round (1386 of 1925);
* **loss-of-sight outages of 0.90-0.93 s**, four times in a ~20 s round, all from the target leaving the
  camera's vertical/horizontal field of view;
* yaw torque saturated at 1.0-1.2 N.m during those outages with reference-vs-feedback error 0.18-0.34 rad.

The first two are *inside* this policy's training envelope (24-45 Hz camera, 5-120 ms latency, dropout to
30 %), and the third is not: the twin's bursts are 1-5 frames (33-167 ms), so a ~1 s loss of sight is
eight times longer than anything it trained with.  These scenarios isolate that.

    python scripts/eval_real_conditions.py --checkpoint checkpoints/best_actor_v47_warmfire_s5.pt
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from eval_checkpoint import load_policy, rollout                     # noqa: E402
from final_comparison import rl_action_fn                            # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg                # noqa: E402

SCENARIOS: dict[str, dict] = {
    # the twin's own nominal, for reference
    "twin_nominal": {},
    # measured camera + measured latency: an 80 fps camera cannot be expressed in integer 100 Hz control
    # steps, so this uses the closest exact cadence (50 Hz) with the measured latency window
    "measured_camera_latency": {"camera_hz_range": (50.0, 50.0),
                                "min_latency_s": 0.0156, "max_latency_s": 0.0189},
    # the powered round's usable-frame rate: 36 % of frames carry a measurement
    "measured_valid_rate_36pct": {"dropout_p": 0.60, "burst_frames": (1, 2)},
    # the margin-20 round: 72 % usable
    "measured_valid_rate_72pct": {"dropout_p": 0.28, "burst_frames": (1, 2)},
    # the loss-of-sight pattern the logs record: ~0.9 s blind every ~5 s
    "outage_0p9s_every_5s": {"outage_period_s": 5.0, "outage_len_s": 0.9},
    # the near-range case: long outages *and* a low usable rate
    "outage_plus_low_rate": {"outage_period_s": 5.0, "outage_len_s": 0.9,
                             "dropout_p": 0.30, "burst_frames": (1, 2)},
    # the measured spurious-target model (`analysis/sim/s3_final_report.md`): 11.27 episodes/min while
    # operating, amplitude median 22.6 deg with a 3.5 % >90 deg tail, duration median 130 ms
    "real_false_targets": {"spurious_rate_per_s": 11.27 / 60.0},
    "real_false_targets_x3": {"spurious_rate_per_s": 3.0 * 11.27 / 60.0},
    # the measured yaw loop, identified from 21.8k live samples (`analysis/agent_D_control.md`):
    # 1.0-1.9 Hz closed-loop bandwidth (recommended 1.3 +- 0.5) against the twin's historical 0.6-4.0
    "measured_gimbal_bandwidth": {"bandwidth_hz_range": (1.0, 1.9)},
    "measured_bandwidth_lower": {"bandwidth_hz_range": (0.6, 1.3)},
}


def scenario_cfg(overrides: dict, chain: dict, base_lead: str, spin: float, steps: int) -> ChainVecCfg:
    """One scenario's configuration: the measured condition *inside* the deployment chain.

    Scenario overrides win over the chain, so a scenario can still pin an axis outright.
    """

    return ChainVecCfg(base_lead=base_lead, spin_rad_s=(spin, spin),
                       episode_seconds=steps / ChainVecCfg().control_hz,
                       **{**chain, **overrides})


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    ap.add_argument("--base_lead", default="ring_track",
                    choices=("cv", "ring", "ring_track", "none"))
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 10.0])
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--eval-seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--out", default=None)
    # The deployment chain (`configs/deployment.yaml`): the measured conditions above are what the *robot*
    # faces, so scoring them without the chain the robot runs would mix a sensor question with a policy one.
    # Same spellings as `eval_checkpoint.py` / `sim2sim_acceptance_table.py`.
    ap.add_argument("--static_gate_omega", type=float, default=None,
                    help="regime gate: drop the learned correction while the estimated ring rate stays below "
                         "this for --static_gate_dwell_s (shipped: 0.5 s threshold, 0.2 s dwell, id channel)")
    ap.add_argument("--static_gate_dwell_s", type=float, default=0.2)
    ap.add_argument("--static_gate_estimator", default="id", choices=("id", "tracker"))
    ap.add_argument("--command_period_s", type=float, nargs="+", default=None,
                    help="command-path hold period(s) in seconds (measured NUC loop: 0.05)")
    ap.add_argument("--cmd_latency_s", type=float, nargs="+", default=None)
    ap.add_argument("--ballistic_envelope", action="store_true")
    args = ap.parse_args(argv)
    chain: dict = {}
    if args.static_gate_omega is not None:
        chain.update(static_gate_omega=float(args.static_gate_omega),
                     static_gate_dwell_s=float(args.static_gate_dwell_s),
                     static_gate_estimator=str(args.static_gate_estimator))
    if args.command_period_s:
        values = [float(v) for v in args.command_period_s]
        chain["command_period_s"] = (values[0], values[-1]) if len(values) > 1 else (values[0],) * 2
    if args.cmd_latency_s:
        values = [float(v) for v in args.cmd_latency_s]
        chain["cmd_latency_s"] = (values[0], values[-1]) if len(values) > 1 else (values[0],) * 2
    if args.ballistic_envelope:
        chain["ballistic_envelope"] = True
    policy = load_policy(args.checkpoint)
    fn = rl_action_fn(policy, memory=True)
    report: dict = {"checkpoint": args.checkpoint, "base_lead": args.base_lead, "rows": {},
                    # the artefact has to say which world it measured, or a reader cannot tell these rows
                    # from the pre-2026-09-26 ones (the section 19/22/23 entries learned that already)
                    "scored_with": {"base_lead": args.base_lead, "spins": list(args.spins),
                                    "num_envs": int(args.num_envs), "steps": int(args.steps),
                                    "eval_seeds": list(args.eval_seeds), "chain": dict(chain)}}
    print(f"{'scenario':26s} {'spin':>5s} {'hits/ep':>8s} {'hit_rate':>9s} {'shots':>6s} "
          f"{'recovery_s':>11s} {'valid_rate':>11s}")
    for name, overrides in SCENARIOS.items():
        for spin in args.spins:
            cfg = scenario_cfg(overrides, chain, args.base_lead, spin, args.steps)
            runs = [rollout(cfg, fn, args.num_envs, args.steps, s) for s in args.eval_seeds]
            row = {
                "hits_per_episode": float(np.mean([r["hits"] for r in runs])),
                "hit_rate": float(np.mean([r["hit_rate"] for r in runs])),
                "shots": float(np.mean([r["shots"] for r in runs])),
                "recovery_s": float(np.mean([r.get("dropout_recovery_s", float("nan")) for r in runs])),
                "valid_rate": float(np.mean([r.get("measurement_valid_rate", float("nan"))
                                             for r in runs])),
                # how much of the episode the deployment regime rule was shut (0.0 when it is not modelled)
                "gate_closed_rate": float(np.mean([r.get("gate_closed_rate", float("nan"))
                                                   for r in runs])),
            }
            report["rows"][f"{name}|spin_{spin:g}"] = row
            print(f"{name:26s} {spin:5.0f} {row['hits_per_episode']:8.2f} {row['hit_rate']:9.3f} "
                  f"{row['shots']:6.1f} {row['recovery_s']:11.3f} {row['valid_rate']:11.3f}")
    out = Path(args.out) if args.out else (ROOT / "evaluation" / "reports" / "real_conditions.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[real-conditions] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
