"""Goal §22 acceptance table: the same frozen policy across the scenario list, twin vs MuJoCo.

    python scripts/sim2sim_acceptance_table.py --checkpoint checkpoints/best_actor_v27_spin25_s7.pt \
        --onnx exports/actor_v27_spin25_s7.onnx

Rows follow the goal's list (Static, Translation, 5/10/15/20 rad/s, Spin + move, Spin reversal,
PnP dropout, High latency, Low bullet speed, High inertia).  Every row runs the *policy* and its
own delta=0 ablation in both engines, so the table answers "how much of the twin's performance
survives the engine change" per scenario rather than on average.

High inertia needs a modified MuJoCo asset (the MJCF inertia is baked in), so that row is reported
for the twin only and marked as such -- modifying the delivered asset is out of scope here.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from final_comparison import rl_action_fn                                  # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv         # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic             # noqa: E402
from simsim_mujoco.sim2sim_eval import BaselinePolicy, OnnxPolicy, run_scenario  # noqa: E402
from common.task_identity import verify_task                                     # noqa: E402


def _log_quantiles(bucket: tuple[float, float], draws: int) -> list[float]:
    """Centred, evenly spaced quantiles of a log-uniform bucket -- how the twin draws its ranges."""

    lo, hi = float(bucket[0]), float(bucket[1])
    ratio = max(hi / max(lo, 1e-9), 1.0)
    return [lo * ratio ** ((i + 0.5) / draws) for i in range(draws)]


def distance_mix(near_frac: float, far_frac: float, draws: int = 4,
                 base_range: tuple[float, float] | None = None,
                 near_range: tuple[float, float] | None = None,
                 far_range: tuple[float, float] | None = None) -> list[float]:
    """MuJoCo distances whose uniform mean mirrors the twin's per-environment bucket mix (goal 9/12).

    The twin draws each environment's range log-uniformly from ``distance_m`` and then moves ``near_frac``
    / ``far_frac`` of them into the near / far buckets (``chain_vec_env`` reset).  The independent engine
    takes one fixed distance per run and this table averages over the list, so the two columns ask the
    same question only when the list carries the same *number of draws per bucket*: for the delivered arm
    (``far_frac 0.25``) that is three quantiles of the base bucket plus the far bucket's median.

    Measured 2026-09-25 on the Static row: 5 m alone reads 0.920, the mix reads 0.881 -- a 0.04 effect
    that flips no verdict but is the difference between "the same question" and "the same nominal row".
    """

    cfg = ChainVecCfg()
    base_range = tuple(base_range if base_range is not None else cfg.distance_m)
    near_range = tuple(near_range if near_range is not None else cfg.near_range_m)
    far_range = tuple(far_range if far_range is not None else cfg.far_range_m)
    buckets: list[tuple[float, tuple[float, float]]] = []
    if float(far_frac) > 0.0:
        buckets.append((float(far_frac), far_range))
    if float(near_frac) > 0.0:
        buckets.append((float(near_frac), near_range))
    base = max(0.0, 1.0 - float(near_frac) - float(far_frac))
    if base > 0.0:
        buckets.append((base, base_range))
    out: list[float] = []
    for frac, bucket in buckets:
        out += _log_quantiles(bucket, max(1, int(round(frac * draws))))
    return sorted(round(value, 3) for value in out)


def twin_run(policy, cfg_kwargs: dict, steps: int = 200, num_envs: int = 128, seeds=(1, 2, 3)):
    out = []
    for seed in seeds:
        cfg = ChainVecCfg(episode_seconds=steps / ChainVecCfg().control_hz,
                          base_lead=twin_run.base_lead, near_frac=twin_run.near_frac,
                          far_frac=twin_run.far_frac, **cfg_kwargs)
        env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
        env.reset()
        fn = rl_action_fn(policy, memory=True)
        info = {}
        for _ in range(steps):
            _, _, _, _, _, info = env.step(fn(env))
        out.append({"hit_rate": float(info["hit_rate"]), "shots": float(info["shots"]),
                    "hits_per_episode": float(info["hits"])})
    return {k: float(np.mean([r[k] for r in out])) for k in out[0]}


def twin_on_grid(policy, cfg_kwargs: dict, distances, *, zero: bool, steps: int = 200,
                  num_envs: int = 128, seeds=(1, 2, 3)) -> tuple[float, float]:
    """The twin column scored at the *same* distances as the MuJoCo column (goal §22: one question).

    Without this the two columns sample different distance sets: the twin draws every environment's range
    continuously (``distance_m`` 0.4-7.7 m plus the far bucket) while MuJoCo takes one distance per run
    through ``distance_mix``.  Measured 2026-09-25 on the Static row: the twin's own draw reads 0.762, the
    *same* twin on the four-point grid reads 0.826, and the harness is insensitive to grid coarseness
    (baseline 0.903 over four points, 0.904 over twelve) -- so much of what looked like a base gap was the
    two columns asking about different distances.  The twin also has a point-blank regime the grid does not
    sample (0.4-0.65 m: base 0.32-0.88), which is why its continuous draw reads harder.

    Returns ``(hit_rate, hits_per_episode)``, both equal-weight means over ``distances``.
    """

    rates, per_episode = [], []
    saved = (getattr(twin_run, "near_frac", 0.0), getattr(twin_run, "far_frac", 0.0),
             getattr(twin_zero, "near_frac", 0.0), getattr(twin_zero, "far_frac", 0.0))
    twin_run.near_frac = twin_zero.near_frac = 0.0
    twin_run.far_frac = twin_zero.far_frac = 0.0
    if not hasattr(twin_run, "base_lead"):          # direct calls outside main() (probes, tests)
        twin_run.base_lead = twin_zero.base_lead = "ring_track"
    try:
        for distance in distances:
            kwargs = dict(cfg_kwargs, distance_m=(float(distance), float(distance)))
            if zero:
                rates.append(twin_zero(policy, kwargs, steps=steps, num_envs=num_envs, seeds=seeds))
            else:
                row = twin_run(policy, kwargs, steps=steps, num_envs=num_envs, seeds=seeds)
                rates.append(float(row["hit_rate"]))
                per_episode.append(float(row["hits_per_episode"]))
    finally:
        (twin_run.near_frac, twin_run.far_frac,
         twin_zero.near_frac, twin_zero.far_frac) = saved
    hits = float(np.mean(per_episode)) if per_episode else float("nan")
    return float(np.mean(rates)), hits


def twin_zero(policy, cfg_kwargs: dict, steps: int = 200, num_envs: int = 128, seeds=(1, 2, 3)):
    inner = rl_action_fn(policy, memory=True)

    def zeroed(env):
        action = np.asarray(inner(env)).copy()
        action[:, :3] = 0.0
        return action

    out = []
    for seed in seeds:
        cfg = ChainVecCfg(episode_seconds=steps / ChainVecCfg().control_hz,
                          base_lead=twin_zero.base_lead, near_frac=twin_zero.near_frac,
                          far_frac=twin_zero.far_frac, **cfg_kwargs)
        env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
        env.reset()
        info = {}
        for _ in range(steps):
            _, _, _, _, _, info = env.step(zeroed(env))
        out.append(float(info["hit_rate"]))
    return float(np.mean(out))


def scenario_rows() -> list:
    """The section 22 scenario list, in one place.

    The acceptance table and the engine-difference report have to describe the same rows; the list
    used to live inside ``main``, which is exactly the shape that drifts.  Each entry is
    ``(name, twin cfg kwargs, MuJoCo kwargs or None for the twin-only row)``.
    """

    rows = [
        ("Static", {"spin_rad_s": (0.0, 0.0)}, dict(spin_rad_s=0.0)),
        # both sides must describe the SAME target: the independent engine's (0, v, 0) is a purely
        # lateral constant velocity, so the twin's speed is pinned to it and its heading band closed to
        # zero.  Without this the twin sampled 0.5-5 m/s (mean 2.75) against a fixed 1.5 m/s, and the
        # row's gap mixed a scenario difference into what reads as an engine difference -- measured:
        # aligning them does NOT close the gap (0.083 twin against 0.223 MuJoCo at 1.5 m/s), so the
        # twins weakness is real, but the number has to mean one scenario either way.
        ("Translation", {"spin_rad_s": (0.0, 0.0), "target_motion": "cv",
                         "target_speed_mps": (1.5, 1.5), "target_heading_band_deg": 0.0},
         dict(spin_rad_s=0.0, target_velocity_mps=(0.0, 1.5, 0.0))),
        ("5 rad/s spin", {"spin_rad_s": (5.0, 5.0)}, dict(spin_rad_s=5.0)),
        ("10 rad/s spin", {"spin_rad_s": (10.0, 10.0)}, dict(spin_rad_s=10.0)),
        ("15 rad/s spin", {"spin_rad_s": (15.0, 15.0)}, dict(spin_rad_s=15.0)),
        ("20 rad/s spin", {"spin_rad_s": (20.0, 20.0)}, dict(spin_rad_s=20.0)),
        ("Spin + move", {"spin_rad_s": (10.0, 10.0), "target_motion": "cv",
                         "target_speed_mps": (1.0, 1.0), "target_heading_band_deg": 0.0},
         dict(spin_rad_s=10.0, target_velocity_mps=(0.0, 1.0, 0.0))),
        ("Spin reversal", {"spin_rad_s": (5.0, 5.0), "spin_flip_per_s": 1.0},
         dict(spin_rad_s=5.0, spin_accel_rad_s2=-5.0)),
        ("PnP dropout 10%", {"spin_rad_s": (10.0, 10.0), "dropout_p": 0.10},
         dict(spin_rad_s=10.0, dropout_p=0.10)),
        ("High latency 120 ms", {"spin_rad_s": (10.0, 10.0), "min_latency_s": 0.12,
                                 "max_latency_s": 0.12},
         dict(spin_rad_s=10.0, latency_ms=120.0)),
        ("Low bullet speed 18 m/s", {"spin_rad_s": (10.0, 10.0), "bullet_speed_mps": 18.0},
         dict(spin_rad_s=10.0, bullet_speed_mps=18.0)),
        ("High inertia (0.7-1.3x, twin only)", {"spin_rad_s": (10.0, 10.0), "dr_extra": True},
         None),
    ]
    return rows


def render_markdown(data: dict) -> str:
    """The markdown view of a table JSON, and the only place the .md is produced from.

    ``--render-md`` re-renders an existing JSON through this function, so the report and the numbers it
    quotes cannot drift apart; ``tests/test_sim2sim_gap_gate.py`` compares the two cell by cell.  The
    first version of this script wrote the markdown to ``--out`` and the JSON beside it, so passing a
    ``.json`` path silently left the committed .md describing an older run.
    """

    scored = data.get("scored_with", {})
    seeds = list(scored.get("mujoco_seeds", [])) or [0, 0, 0]
    lines = [
        "# Sim2Sim 验收表（goal §22）", "",
        f"检查点 `{Path(str(scored.get('checkpoint', '?'))).name}`、"
        f"ONNX `{Path(str(scored.get('onnx', '?'))).name}`；"
        f"基座 `{scored.get('base_lead', '?')}`、距离桶 near/far = "
        f"{float(scored.get('near_frac', 0.0)):g}/{float(scored.get('far_frac', 0.0)):g}"
        "（必须与训练一致）；两引擎同一冻结策略、同一门控、同一弹丸模型。", "",
        # Two tables that differ only in the deployment regime rule look identical without this line: the
        # rule is what decides whether the learned correction reaches the gimbal at all, and it is set in
        # configs/deployment.yaml, not in the policy.
        ("部署区制门：**开**，门槛 |ω̂| < "
         f"{float(scored.get('static_gate_omega')):g} rad/s 持续 {float(scored.get('static_gate_dwell_s')):g} s"
         f"（通道 `{scored.get('gate_estimator')}`，configs/deployment.yaml -> regime）"
         if scored.get("static_gate_omega") is not None else
         "部署区制门：**关**（该表未建模 configs/deployment.yaml 的 `regime` 规则，即策略的修正无条件到达云台）"),
        "",
        ("twin 侧按与 MuJoCo 列**相同的距离网格**逐点评分（等权平均）" if scored.get("twin_on_grid")
         else "twin 侧每个环境按训练分布自行抽距离") + "；"
        f"twin 侧 = 3 评估种子 x 128 环境 x 200 步；MuJoCo 侧 = {len(seeds)} 个种子 x "
        f"{float(scored.get('mujoco_seconds', 0.0)):g} s（每行 ~30-50 发，单种子噪声约 ±0.15，故取均值）。",
        "",
        "| 场景 | twin 命中率 | twin Δ≡0 | twin 命中/回合 | MuJoCo 命中率 | MuJoCo Δ≡0 | 引擎差 |",
        "|---|---|---|---|---|---|---|",
    ]
    for name, row in data.items():
        if not isinstance(row, dict) or "twin_hit" not in row:
            continue
        mujoco = row.get("mujoco_hit")
        fmt = lambda value: "-" if value is None else f"{value:.3f}"      # noqa: E731
        gap = "-" if mujoco is None else f"{row['twin_hit'] - mujoco:+.3f}"
        lines.append(f"| {name} | {row['twin_hit']:.3f} | {row['twin_zero_delta']:.3f} | "
                     f"{row['twin_hits_per_episode']:.2f} | {fmt(mujoco)} | "
                     f"{fmt(row.get('mujoco_zero_delta'))} | {gap} |")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=None)
    ap.add_argument("--onnx", default=None)
    ap.add_argument("--render-md", default=None, metavar="JSON",
                    help="re-render the markdown view of an existing table JSON instead of running "
                         "the sweeps (--checkpoint/--onnx are then not needed)")
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                         / "sim2sim_acceptance.md"))
    ap.add_argument("--near_frac", type=float, default=0.0,
                    help="distance-bucket fraction the policy was trained with (must match)")
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--mujoco_seconds", type=float, default=2.0,
                    help="MuJoCo run length per row (6 s keeps the shot count ~50 per row)")
    ap.add_argument("--mujoco_seeds", type=int, nargs="+", default=[0, 1, 2],
                    help="MuJoCo rows are single runs of a few seconds, so one seed carries roughly "
                         "+-0.15 of shot noise on the hit rate; the row reports the mean over these "
                         "seeds (the twin side already averages 3 seeds x 128 envs)")
    ap.add_argument("--mujoco_distances", type=float, nargs="+", default=[5.0],
                    help="distances the MuJoCo row is evaluated at (mean over them).  The twin side "
                         "samples the range it was trained on, so an arm trained with --near_frac / "
                         "--far_frac buckets must be scored at more than one distance: pass e.g. "
                         "`1.0 5.0 9.5` for a far-bucket arm, otherwise the MuJoCo column is "
                         "measured at 5 m only and the two engines no longer get the same question.")
    ap.add_argument("--base_lead", default="ring", choices=("cv", "ring", "ring_track"),
                    help="base the policy corrects; must match training")
    ap.add_argument("--twin-on-grid", action="store_true",
                    help="score the twin at the *same* distances as the MuJoCo column (equal-weight mean) "
                         "instead of letting each twin environment draw its own range.  The two columns only "
                         "describe one scenario when they sample the same distances: measured on the Static "
                         "row, the twin's own draw reads 0.762 where the four-point grid reads 0.826")
    ap.add_argument("--distance-mix", action="store_true",
                    help="score MuJoCo over the twin's own range mix (log-uniform quantiles of its "
                         "base/near/far buckets) instead of the single --mujoco_distances list")
    ap.add_argument("--static_gate_omega", type=float, default=None,
                    help="model the deployment regime rule in *both* columns: while the estimated ring "
                         "rate stays below this for --static_gate_dwell_s the learned correction is dropped "
                         "(configs/deployment.yaml -> regime.static_gate_omega_rad_s).  Off by default: that "
                         "is the protocol every artefact before 2026-09-26 was scored with")
    ap.add_argument("--static_gate_dwell_s", type=float, default=0.0,
                    help="how long the estimate has to stay low before the gate shuts (the shipped value "
                         "is 0.2 s; without a dwell the gate also shuts through spin reversals)")
    ap.add_argument("--gate_estimator", default="id", choices=("id", "naive"),
                    help="rate channel the gate reads.  'id' is the shipped one (plate id, does not fold at "
                         "spin); 'naive' is the twin's coasting tracker rate, the analogue of the bridge's "
                         "RotationRateEstimator rather than a copy of it")
    ap.add_argument("--twin_only", action="store_true",
                    help="score the twin columns only.  The MuJoCo half is the expensive one, so a paired A/B "
                         "of a twin-side switch should use this and then confirm the winner in both engines")
    args = ap.parse_args(argv)
    if args.distance_mix:
        args.mujoco_distances = distance_mix(args.near_frac, args.far_frac)
        print(f"[table] distance mix for near/far = {args.near_frac:g}/{args.far_frac:g}: "
              f"{args.mujoco_distances}")
    if args.render_md:
        path = Path(args.render_md)
        payload = json.loads(path.read_text(encoding="utf8"))
        md_path = path.with_suffix(".md")
        md_path.write_text(render_markdown(payload), encoding="utf8")
        print(f"[table] rendered {md_path.name} from {path.name}")
        return 0
    if not args.checkpoint or not args.onnx:
        ap.error("--checkpoint and --onnx are required unless --render-md is used")
    twin_run.near_frac = args.near_frac
    twin_run.far_frac = args.far_frac
    twin_run.base_lead = args.base_lead
    twin_zero.near_frac = args.near_frac
    twin_zero.far_frac = args.far_frac
    twin_zero.base_lead = args.base_lead
    payload = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
    verify_task(payload, args.base_lead)   # goal 0.15: the base is part of the task, not a preference
    policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
    policy.load_state_dict(payload["policy"])
    policy.eval()
    # The regime rule is a property of the *deployment*, so when it is scored both columns have to run it;
    # the twin spells the channel "tracker" where the bridge/harness spell it "naive".
    gate_twin = ({} if args.static_gate_omega is None else
                 {"static_gate_omega": args.static_gate_omega,
                  "static_gate_dwell_s": args.static_gate_dwell_s,
                  "static_gate_estimator": "id" if args.gate_estimator == "id" else "tracker"})
    gate_mj = ({} if args.static_gate_omega is None else
               {"static_gate_omega": args.static_gate_omega,
                "gate_dwell_s": args.static_gate_dwell_s,
                "gate_estimator": args.gate_estimator})
    rows = scenario_rows()
    data: dict = {}
    for name, twin_kwargs, mj_kwargs in rows:
        twin_kwargs = {**twin_kwargs, **gate_twin}
        if args.twin_on_grid:
            t_hit_rate, t_hits = twin_on_grid(policy, twin_kwargs, args.mujoco_distances, zero=False)
            t_hit = {"hit_rate": t_hit_rate, "hits_per_episode": t_hits}
            t_zero = twin_on_grid(policy, twin_kwargs, args.mujoco_distances, zero=True)[0]
        else:
            t_hit = twin_run(policy, twin_kwargs)
            t_zero = twin_zero(policy, twin_kwargs)
        if mj_kwargs is None or args.twin_only:
            mj_hit = mj_zero = None
        else:
            spin = float(mj_kwargs["spin_rad_s"])
            rest = {k: v for k, v in mj_kwargs.items() if k != "spin_rad_s"}
            mj_runs = [run_scenario(spin, OnnxPolicy(args.onnx), seconds=args.mujoco_seconds,
                                    camera_hz=30.0, seed=int(s), base_lead=args.base_lead,
                                    distance_m=float(d), **rest, **gate_mj)
                       for s in args.mujoco_seeds for d in args.mujoco_distances]
            # the MuJoCo delta=0 reference is the harness's own baseline policy (aim at the
            # measurement, fire whenever the gate allows)
            mj_zero_runs = [run_scenario(spin, BaselinePolicy(), seconds=args.mujoco_seconds,
                                         camera_hz=30.0, seed=int(s), base_lead=args.base_lead,
                                         distance_m=float(d), **rest, **gate_mj)
                            for s in args.mujoco_seeds for d in args.mujoco_distances]
            hits = [float(r["hit_rate"]) for r in mj_runs]
            mj_hit = float(np.mean(hits))
            mj_zero = float(np.mean([float(r["hit_rate"]) for r in mj_zero_runs]))
            mj_spread = float(max(hits) - min(hits)) if len(hits) > 1 else 0.0
        data[name] = {"twin_hit": t_hit["hit_rate"], "twin_zero_delta": t_zero,
                      "twin_hits_per_episode": t_hit["hits_per_episode"],
                      "mujoco_hit": mj_hit, "mujoco_zero_delta": mj_zero,
                      "mujoco_seeds": list(args.mujoco_seeds),
                      "mujoco_distances": list(args.mujoco_distances),
                      "mujoco_spread": mj_spread if mj_hit is not None else None}
    # The table is only readable if the protocol travels with it.  The first committed version of this
    # artefact did not carry it, and it turned out to have been scored on the `ring` base while the
    # delivered policy corrects `ring_track` -- the mismatch the CLI help warns about, invisible in the
    # numbers.  tests/test_sim2sim_gap_gate.py reads this block back.
    data["scored_with"] = {"base_lead": args.base_lead, "near_frac": args.near_frac,
                           "far_frac": args.far_frac, "mujoco_seconds": args.mujoco_seconds,
                           "mujoco_seeds": list(args.mujoco_seeds),
                           "mujoco_distances": list(args.mujoco_distances),
                           "checkpoint": str(args.checkpoint), "onnx": str(args.onnx),
                           "twin_on_grid": bool(args.twin_on_grid),
                           "twin_only": bool(args.twin_only),
                           # the deployment regime rule, when it was scored at all: a table run with and
                           # without it answers two different questions and the two must not be compared
                           # cell by cell (the gate only exists on the ring bases)
                           "static_gate_omega": args.static_gate_omega,
                           "static_gate_dwell_s": (args.static_gate_dwell_s
                                                   if args.static_gate_omega is not None else None),
                           "gate_estimator": (args.gate_estimator
                                              if args.static_gate_omega is not None else None)}
    out = Path(args.out)
    md_path = out.with_suffix(".md")
    json_path = out.with_suffix(".json")
    markdown = render_markdown(data)
    md_path.write_text(markdown, encoding="utf8")
    json_path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf8")
    print("\n".join(markdown.splitlines()[4:]))
    print(f"[table] wrote {md_path.name} and {json_path.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
