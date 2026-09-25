"""Re-judge every shot of both engines with the same referee (goal 21's difference report).

The twin and the harness each decide "hit" with their own projectile code, so a row-level hit rate cannot
say whether the two disagree about *aiming* or about *judging*.  This probe logs the launch state of every
shot in both engines (the twin from its own released projectile, the harness from the new ``shot_log``
hook), replays all of them through ``evaluation/projectile.py`` -- one referee for both -- and reports the
engine's own verdict next to the referee's, plus the miss distance at the plate plane in millimetres.

    python scripts/probe_shot_replay.py --distance 4.703
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from evaluation.projectile import simulate_shot                            # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv         # noqa: E402
from simsim_mujoco.sim2sim_eval import BaselinePolicy, run_scenario        # noqa: E402

GRAVITY = 9.81


def twin_shots(distance: float, seconds: float, num_envs: int, seed: int, dr_scale: float):
    """Launch states of every shot the training env fires, plus its own hit bookkeeping."""

    dt = 1.0 / ChainVecCfg().control_hz
    cfg = ChainVecCfg(spin_rad_s=(0.0, 0.0), distance_m=(distance, distance), near_frac=0.0,
                      far_frac=0.0, base_lead="ring_track", episode_seconds=seconds,
                      dr_scale=dr_scale)
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
    env.reset()
    action = np.zeros((num_envs, 4), np.float32)
    action[:, 3] = 1.0
    shots = []
    info = {}
    prev_timer = env.fire_timer.clone()
    for _ in range(int(round(seconds / dt))):
        _, _, _, _, _, info = env.step(action)
        spawned = env.fire_timer > prev_timer + 1e-6
        prev_timer = env.fire_timer.clone()
        if not bool(spawned.any()):
            continue
        plates, normals = env._plates()
        for e in torch.nonzero(spawned).flatten().tolist():
            # the release happens in this same tick and the projectile was then advanced one step;
            # the newest slot is the one with the smallest age
            slot = int(torch.argmin(env.proj_age[e]))
            vel = env.proj_vel[e, slot] + torch.tensor([0.0, 0.0, GRAVITY * dt])
            pos = env.proj_pos[e, slot] - vel * dt
            shots.append({"muzzle": pos.tolist(), "vel": vel.tolist(),
                          "plates": plates[e].tolist(), "normals": normals[e].tolist(),
                          "engine_hit": None})
    own = {"shots": float(info["shots"]), "hit_rate": float(info["hit_rate"])}
    return shots, own


def harness_shots(distance: float, seconds: float, seeds, base_lead: str):
    log = []
    own_hits = own_shots = 0
    for seed in seeds:
        result = run_scenario(0.0, BaselinePolicy(), seconds=seconds, seed=int(seed),
                              base_lead=base_lead, distance_m=float(distance), shot_log=log)
        own_hits += int(result["hits"])
        own_shots += int(result["shots"])
    return log, {"shots": own_shots / max(len(list(seeds)), 1),
                 "hit_rate": (own_hits / own_shots) if own_shots else 0.0}


def motion_from(spec):
    """(plates, normals) at ``tau`` seconds after launch, from either engine's logged kinematics.

    Logging the ring means the referee can judge a shot against the armour *at impact time* instead of the
    launch snapshot -- which for a 20 rad/s target is 4 rad of travel and made every spinning row's miss
    distance meaningless.  Both engines are deterministic, so this is a rebuild, not an approximation.
    """

    if spec is None:
        return None
    if spec["kind"] == "ring":
        from gimbal_lab.assets.gimbal_asset import ChainTargetRing
        ring = ChainTargetRing(**spec["params"])
        return lambda tau: ring.state(float(spec["t0"]) + tau)
    if spec["kind"] == "trajectory":
        # the twin's ring flips spin_dir at random times, so it cannot be rebuilt from one tick; the
        # probe samples the env's own _plates() every control step instead (10 ms, ~1.6 mm of chord
        # error at 20 rad/s) and this interpolates between those samples
        times = np.asarray(spec["t"], dtype=float)
        plates = np.asarray(spec["plates"], dtype=float)
        normals = np.asarray(spec["normals"], dtype=float)
        def state(tau: float):
            target = times[0] + tau
            j = int(np.clip(np.searchsorted(times, target, side="right") - 1, 0, len(times) - 1))
            k = min(j + 1, len(times) - 1)
            if k == j or times[k] <= times[j]:
                return plates[j].copy(), normals[j].copy()
            w = float(np.clip((target - times[j]) / (times[k] - times[j]), 0.0, 1.0))
            return (1.0 - w) * plates[j] + w * plates[k], (1.0 - w) * normals[j] + w * normals[k]
        return state
    if spec["kind"] == "twin":
        phase0 = float(spec["phase"])
        spin = float(spec["spin_signed"])
        radius = float(spec["radius"])
        centre = np.asarray(spec["centre"], dtype=float)
        velocity = np.asarray(spec["target_vel"], dtype=float)
        offsets = np.arange(4) * (math.pi / 2.0)
        def state(tau: float):
            ang = phase0 + spin * tau + offsets
            normals = np.stack([np.cos(ang), np.sin(ang), np.zeros_like(ang)], axis=-1)
            moved = centre + velocity * tau
            moved[2] = centre[2]                     # the twin keeps the plate height fixed
            return moved + radius * normals, normals
        return state
    raise ValueError(f"unknown motion kind {spec['kind']!r}")


def referee(shots, has_velocity: bool, limit: int = 400, seed: int = 0, use_motion: bool = False):
    """One ruler for both engines: the launch-time plate snapshot unless ``use_motion`` is set.

    ``use_motion`` rebuilds the armour from the logged kinematics and is exact for the harness's ring.
    It is off by default because the *twin* cannot be rebuilt that way: ``spin_flip_per_s = 0.15``
    reverses its ring at random times (about 45 % of 4 s episodes per the B1 work), so a motion-aware
    referee would judge the two engines with different rulers -- the mistake this whole family of
    reports exists to avoid.
    """
    if use_motion:
        # only the shots whose armour motion was logged can be judged against the impact-time plate;
        # sampling from that pool keeps one ruler for every shot in the row
        shots = [shot for shot in shots if shot.get("motion")]
    if len(shots) > limit:
        rng = np.random.default_rng(seed)
        picks = sorted(rng.choice(len(shots), size=limit, replace=False).tolist())
        shots = [shots[i] for i in picks]
    verdicts, misses, crossed = [], [], []
    for shot in shots:
        if has_velocity:
            vel = np.asarray(shot["vel"], dtype=float)
            speed = float(np.linalg.norm(vel))
            yaw = math.atan2(vel[1], vel[0])
            pitch = math.asin(float(np.clip(vel[2] / max(speed, 1e-9), -1.0, 1.0)))
        else:
            yaw, pitch, speed = shot["yaw"], shot["pitch"], shot["bullet_speed_mps"]
        # 1e-4 is still RK4 and five times cheaper than the 2e-5 default; the two agreements measured
        # in test_projectile_engine_agreement.py are two orders of magnitude coarser than that
        motion = motion_from(shot.get("motion")) if use_motion else None
        result = simulate_shot(np.asarray(shot["muzzle"], dtype=float), yaw, pitch, speed,
                               np.asarray(shot["plates"], dtype=float),
                               np.asarray(shot["normals"], dtype=float), dt=1.0e-4,
                               plates_fn=motion)
        verdicts.append(bool(result.hit))
        at_impact = (motion(result.flight_time)[0] if motion is not None
                     else np.asarray(shot["plates"], dtype=float))
        # the miss distance is only defined for a shot that actually crossed a plate *plane*; a shot
        # that flies past the ring ends on the ground metres away and would otherwise dominate the p50
        # (measured 2026-09-25: spinning rows read 2-5 m p50 before this distinction, which says
        # "they missed completely", not "how well they aimed")
        ok = result.reason == "ok"
        crossed.append(bool(ok))
        misses.append(float(np.min(np.linalg.norm(at_impact - result.impact_point, axis=1))) * 1000.0
                      if ok else float("nan"))
    return np.array(verdicts), np.array(misses), np.array(crossed)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--distance", type=float, default=4.703)
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--dr-scale", type=float, default=0.0)
    ap.add_argument("--mujoco-seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--base-lead", default="ring_track")
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports" / "shot_replay.json"))
    args = ap.parse_args(argv)

    twin_log, twin_own = twin_shots(args.distance, args.seconds, args.num_envs, args.seed,
                                    args.dr_scale)
    harness_log, harness_own = harness_shots(args.distance, args.seconds, args.mujoco_seeds,
                                             args.base_lead)
    twin_verdict, twin_miss, twin_crossed = referee(twin_log, has_velocity=True)
    harness_verdict, harness_miss, harness_crossed = referee(harness_log, has_velocity=False)

    print(f"distance {args.distance:g} m, {args.seconds:g} s, twin dr_scale={args.dr_scale:g}, "
          f"base_lead={args.base_lead}")
    for name, own, verdict, miss, crossed in (
            ("twin  ", twin_own, twin_verdict, twin_miss, twin_crossed),
            ("mujoco", harness_own, harness_verdict, harness_miss, harness_crossed)):
        if verdict.size == 0:
            print(f"  {name}: no shots")
            continue
        print(f"  {name}: own hit {own['hit_rate']:.3f} | referee hit {verdict.mean():.3f} | "
              f"crossed {crossed.mean():.3f} | miss mm p50/p90 (crossed only) "
              f"{np.nanpercentile(miss, 50):.0f}/{np.nanpercentile(miss, 90):.0f}")
    payload = {"distance_m": args.distance, "seconds": args.seconds, "base_lead": args.base_lead,
               "twin": {**twin_own, "referee_hit_rate": float(twin_verdict.mean()) if twin_verdict.size
                        else None, "miss_mm_p50": float(np.percentile(twin_miss, 50)) if twin_miss.size
                        else None, "miss_mm_p90": float(np.percentile(twin_miss, 90)) if twin_miss.size
                        else None, "shots_logged": len(twin_log)},
               "mujoco": {**harness_own, "referee_hit_rate": float(harness_verdict.mean())
                          if harness_verdict.size else None,
                          "miss_mm_p50": float(np.percentile(harness_miss, 50)) if harness_miss.size
                          else None,
                          "miss_mm_p90": float(np.percentile(harness_miss, 90)) if harness_miss.size
                          else None, "shots_logged": len(harness_log)}}
    out = Path(args.out)
    out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf8")
    print(f"[replay] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
