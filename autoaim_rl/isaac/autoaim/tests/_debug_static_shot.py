"""Scratch: why do two of eight perfectly-aimed static shots miss?"""

import sys
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from autoaim_core import AutoAimConfig  # noqa: E402
from autoaim_vec import VecAutoAimCore  # noqa: E402

cfg = AutoAimConfig(
    spin_speed_min_rad_s=0.0, spin_speed_max_rad_s=0.0, spin_modulation_hz=0.0,
    spin_flip_prob_per_s=0.0, spin_slew_per_s=1.0e6, perception_pos_sigma_m=0.0,
    perception_angle_sigma_rad=0.0, perception_dropout_p=0.0, perception_latency_s=0.0,
)
core = VecAutoAimCore(8, config=cfg, device="cpu", seed=7)
core.reset()
aim, best = core.intercept_point()
d = aim - core._muzzle()
core.yaw = torch.atan2(d[:, 1], d[:, 0])
core.pitch = torch.atan2(d[:, 2], d[:, :2].norm(dim=-1))
core.yaw_rate = torch.zeros_like(core.yaw)
core.pitch_rate = torch.zeros_like(core.pitch)
fire = torch.zeros(8, 3)
fire[:, 2] = 1.0
core.step(fire)
noop = torch.zeros_like(fire)
noop[:, 2] = -1.0
_, pos, normal, _ = core._armor_geometry()
flight = (pos[:, best[0]] if False else pos.gather(1, best[:, None, None].expand(-1, 1, 3)).squeeze(1))
print("env  plate  dist   drop_aim_z  muzzle_z  |aim-true|  plate_z")
for i in range(8):
    t = float((flight[i] - core._muzzle()[i]).norm()) / cfg.bullet_speed_mps
    print(
        f"{i:3d} {int(best[i]):6d} {float((flight[i]-core._muzzle()[i]).norm()):5.2f} "
        f"{float(aim[i,2]):9.3f} {float(core._muzzle()[i,2]):8.3f} "
        f"{float((aim[i]-flight[i]).norm()):9.3f} {float(flight[i,2]):8.3f} drop={0.5*9.81*t*t:.3f}"
    )
hist = []
for step in range(80):
    out = core.step(noop)
    live = core.proj_alive[:, 0]
    if bool(live.any()):
        p = core.proj_pos[:, 0]
        dist_to_plate = (p - flight).norm(dim=-1)
        hist.append((step, dist_to_plate.clone()))
print("env  min_dist  at_step  hit  miss")
for i in range(8):
    ds = [float(h[1][i]) for h in hist]
    if ds:
        m, k = min(ds), ds.index(min(ds))
        print(f"{i:3d} {m:9.3f} {k:7d} {float(core.hits[i]):4.0f} {float(core.misses[i]):5.0f}")
print("obs finite:", bool(torch.isfinite(core.obs).all()))
