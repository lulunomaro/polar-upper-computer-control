"""Goal 21's difference report, with one referee for both engines.

The section 22 table gives one hit rate per row per engine, and the two engines each decide "hit" with their
own projectile code, so a gap cannot say whether they disagree about *aiming* or about *judging*.  This
report re-judges every shot of both engines with ``evaluation/projectile.py`` (one referee, ``dt=1e-4``)
against the plate set the shooting engine saw, and prints the shared metric the spec's metric list was
missing: the miss distance at the plate plane in millimetres.

    python scripts/probe_engine_difference_report.py            # writes the JSON + markdown report
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv            # noqa: E402
from probe_shot_replay import GRAVITY, referee                               # noqa: E402
from sim2sim_acceptance_table import distance_mix, scenario_rows            # noqa: E402
from simsim_mujoco.sim2sim_eval import BaselinePolicy, run_scenario          # noqa: E402


def twin_log_for(cfg_kwargs: dict, seconds: float, num_envs: int, seed: int, dr_scale: float):
    """Launch state of every shot the twin fires under ``cfg_kwargs``, plus its own hit bookkeeping.

    Every shot carries a sampled plate trajectory.  The twin's ring reverses ``spin_dir`` at random times
    (``spin_flip_per_s``), so it cannot be rebuilt from one tick the way the harness's ``ChainTargetRing``
    can; sampling the env's own ``_plates()`` at every control step is what lets one referee judge both
    engines against the armour at impact time.  Arrays are preallocated, so tracking every shot costs about
    7 kB each instead of a Python list per sample.
    """

    dt = 1.0 / ChainVecCfg().control_hz
    samples = 36                      # 0.36 s at the control step: longer than any flight in this range
    cfg = ChainVecCfg(episode_seconds=seconds, near_frac=0.0, far_frac=0.0, base_lead="ring_track",
                      dr_scale=dr_scale, **cfg_kwargs)
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
    env.reset()
    action = np.zeros((num_envs, 4), np.float32)
    action[:, 3] = 1.0                      # the delta=0, always-fire ablation
    shots, info = [], {}
    prev_timer = env.fire_timer.clone()
    pending: list = []
    for step in range(int(round(seconds / dt))):
        _, _, _, _, _, info = env.step(action)
        t_now = (step + 1) * dt
        spawned = env.fire_timer > prev_timer + 1e-6
        prev_timer = env.fire_timer.clone()
        plates, normals = env._plates()
        for entry in pending:
            count = entry["n"]
            if count < samples:
                entry["t"][count] = t_now
                entry["plates"][count] = plates[entry["env"]].numpy()
                entry["normals"][count] = normals[entry["env"]].numpy()
                entry["n"] = count + 1
        pending = [entry for entry in pending if entry["n"] < samples]
        if not bool(spawned.any()):
            continue
        for e in torch.nonzero(spawned).flatten().tolist():
            slot = int(torch.argmin(env.proj_age[e]))
            vel = env.proj_vel[e, slot] + torch.tensor([0.0, 0.0, GRAVITY * dt])
            pos = env.proj_pos[e, slot] - vel * dt
            entry = {"env": e, "n": 0, "t": np.zeros(samples),
                     "plates": np.zeros((samples, 4, 3)), "normals": np.zeros((samples, 4, 3))}
            pending.append(entry)
            shots.append({"muzzle": pos.tolist(), "vel": vel.tolist(),
                          "plates": plates[e].tolist(), "normals": normals[e].tolist(),
                          "_entry": entry})
    for shot in shots:
        entry = shot.pop("_entry", None)
        if entry is not None and entry["n"] >= 2:
            shot["motion"] = {"kind": "trajectory", "t": entry["t"][:entry["n"]],
                              "plates": entry["plates"][:entry["n"]],
                              "normals": entry["normals"][:entry["n"]]}
    return shots, {"shots_per_episode": float(info.get("shots", 0.0)),
                   "hit_rate": float(info.get("hit_rate", 0.0)),
                   "tracking_error_deg": float(info.get("tracking_error_deg", float("nan"))),
                   "shots_per_hit": float(info.get("shots_per_hit", float("nan"))),
                   "time_to_first_hit_s": float(info.get("time_to_first_hit_s", float("nan"))),
                   "center_hit_rate": float(info.get("center_hit_rate", float("nan"))),
                   "trajectories": sum(1 for shot in shots if shot.get("motion"))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=4.0)
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--dr-scale", type=float, default=0.0)
    ap.add_argument("--mujoco-seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--referee-shots", type=int, default=300)
    ap.add_argument("--base-lead", default="ring_track")
    ap.add_argument("--far-frac", type=float, default=0.25)
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                         / "engine_difference_report.json"))
    args = ap.parse_args(argv)

    rows_out = {}
    for name, twin_kwargs, mj_kwargs in scenario_rows():
        twin_shots, twin_own = twin_log_for(twin_kwargs, args.seconds, args.num_envs, args.seed,
                                            args.dr_scale)
        entry = {"twin_own_hit": twin_own["hit_rate"], "twin_shots": len(twin_shots),
                 "twin_tracking_error_deg": twin_own["tracking_error_deg"],
                 "twin_shots_per_hit": twin_own["shots_per_hit"],
                 "twin_time_to_first_hit_s": twin_own["time_to_first_hit_s"],
                 "twin_center_hit_rate": twin_own["center_hit_rate"]}
        if twin_shots:
            verdict, miss, crossed = referee(twin_shots, has_velocity=True,
                                             limit=args.referee_shots,
                                             use_motion=True)   # sampled trajectories
            entry.update({"twin_referee_hit": float(verdict.mean()),
                          "twin_crossed_rate": float(crossed.mean()),
                          "twin_miss_mm_p50": float(np.nanpercentile(miss, 50)),
                          "twin_miss_mm_p90": float(np.nanpercentile(miss, 90))})
        if mj_kwargs is None:
            entry["mujoco_own_hit"] = None
            rows_out[name] = entry
            continue
        log: list = []
        hits = shots_total = 0
        track_errs: list = []
        shots_per_hit_run: list = []
        first_hit_run: list = []
        center_run: list = []
        spin = float(mj_kwargs["spin_rad_s"])
        rest = {k: v for k, v in mj_kwargs.items() if k != "spin_rad_s"}
        # the same range mix the section 22 table scores on, so the two artifacts describe one protocol
        for seed in args.mujoco_seeds:
            for distance in distance_mix(0.0, args.far_frac):
                result = run_scenario(spin, BaselinePolicy(), seconds=args.seconds, seed=int(seed),
                                      base_lead=args.base_lead, distance_m=float(distance),
                                      shot_log=log, **rest)
                hits += int(result["hits"])
                shots_total += int(result["shots"])
                track_errs.append(float(result.get("tracking_error_deg", float("nan"))))
                if result.get("shots_per_hit"):
                    shots_per_hit_run.append(float(result["shots_per_hit"]))
                if result.get("time_to_first_hit_s") is not None:
                    first_hit_run.append(float(result["time_to_first_hit_s"]))
                center_run.append(float(result.get("center_hit_rate", float("nan"))))
        if shots_total != len(log):
            # the first version accumulated outside the distance loop and silently reported only the
            # farthest distance's rate; the log is the ground truth for "how many shots were fired"
            raise SystemExit(f"{name}: pooled shots {shots_total} != logged {len(log)}")
        entry["mujoco_own_hit"] = (hits / shots_total) if shots_total else None
        entry["mujoco_shots"] = len(log)
        entry["mujoco_tracking_error_deg"] = float(np.nanmean(track_errs)) if track_errs else None
        entry["mujoco_shots_per_hit"] = (float(np.mean(shots_per_hit_run)) if shots_per_hit_run
                                         else None)
        entry["mujoco_time_to_first_hit_s"] = (float(np.mean(first_hit_run)) if first_hit_run else None)
        entry["mujoco_center_hit_rate"] = float(np.nanmean(center_run)) if center_run else None
        if log:
            verdict, miss, crossed = referee(log, has_velocity=False, limit=args.referee_shots,
                                             use_motion=True)    # same ruler: impact-time armour
            entry.update({"mujoco_referee_hit": float(verdict.mean()),
                          "mujoco_crossed_rate": float(crossed.mean()),
                          "mujoco_miss_mm_p50": float(np.nanpercentile(miss, 50)),
                          "mujoco_miss_mm_p90": float(np.nanpercentile(miss, 90))})
        rows_out[name] = entry
        twin_miss = entry.get("twin_miss_mm_p50")
        mj_miss = entry.get("mujoco_miss_mm_p50")
        print(f"{name:32s} twin own {entry['twin_own_hit']:.3f} ref "
              f"{entry.get('twin_referee_hit', float('nan')):.3f} "
              f"miss {twin_miss if twin_miss else float('nan'):6.0f} "
              f"trk {entry['twin_tracking_error_deg']:5.2f} | "
              f"mj own {entry['mujoco_own_hit'] if entry['mujoco_own_hit'] is not None else float('nan'):.3f} "
              f"ref {entry.get('mujoco_referee_hit', float('nan')):.3f} "
              f"miss {mj_miss if mj_miss else float('nan'):6.0f} "
              f"trk {entry['mujoco_tracking_error_deg'] if entry['mujoco_tracking_error_deg'] else float('nan'):5.2f}")

    payload = {"seconds": args.seconds, "num_envs": args.num_envs, "base_lead": args.base_lead,
               "far_frac": args.far_frac, "dr_scale": args.dr_scale,
               "mujoco_seeds": [int(s) for s in args.mujoco_seeds],
               "referee": "evaluation/projectile.py RK4 dt=1e-4, static plate snapshot",
               "rows": rows_out}
    out = Path(args.out)
    out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf8")
    print(f"[difference] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
