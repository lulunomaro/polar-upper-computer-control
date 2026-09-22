"""Scratch probe: is the reward landscape monotone towards the target?

Fixes the gimbal start at yaw=+0.30 rad (target dead ahead at yaw=0) and holds a constant yaw-rate
command for a whole episode.  A sane reward must prefer the command that turns *towards* the
target (negative here).
"""

import sys
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from autoaim_core import AutoAimConfig  # noqa: E402
from autoaim_vec import DrCfg, VecAutoAimCore  # noqa: E402


def trial(cmd_yaw: float, dr: DrCfg, steps: int = 600, n: int = 256, chase: bool = False) -> dict:
    core = VecAutoAimCore(n, config=AutoAimConfig(), device="cpu", seed=3, dr=dr)
    core.reset()
    core.yaw = torch.full_like(core.yaw, 0.30)     # start 17 deg off bore
    core.pitch = torch.zeros_like(core.pitch)
    core.yaw_rate = torch.zeros_like(core.yaw)
    core.pitch_rate = torch.zeros_like(core.pitch)
    for _ in range(steps):
        if chase:
            aim = core.intercept_point()[0] - core._muzzle()
            yaw_d = torch.atan2(aim[:, 1], aim[:, 0])
            pitch_d = torch.atan2(aim[:, 2], aim[:, :2].norm(dim=-1))
            dy = torch.remainder(yaw_d - core.yaw + torch.pi, 2.0 * torch.pi) - torch.pi
            cmd = torch.stack((dy * 3.0, pitch_d * 3.0, -torch.ones_like(dy)), dim=-1)
        else:
            fire = torch.full_like(core.yaw, -1.0)
            cmd = torch.stack((torch.full_like(core.yaw, cmd_yaw), torch.zeros_like(core.yaw), fire), dim=-1)
        core.step(cmd)
    return {
        "cmd": "chase" if chase else f"{cmd_yaw:+.2f}",
        "ep_reward": float(core.ep_reward.mean()),
        "aim_err_deg": float(torch.rad2deg(core.aim_error_rad()).mean()),
        "final_yaw": float(core.yaw.mean()),
    }


def main() -> None:
    for label, dr in (("DR ON", DrCfg(enabled=True)), ("DR OFF", DrCfg(enabled=False))):
        print(f"=== {label} ===")
        print(f"{'yaw cmd':>8s} {'ep_reward':>11s} {'aim_err(deg)':>13s} {'final_yaw':>10s}")
        for c in (-0.30, -0.10, 0.0, 0.10, 0.30):
            r = trial(c, dr)
            print(f"{r['cmd']:>8s} {r['ep_reward']:11.1f} {r['aim_err_deg']:13.2f} {r['final_yaw']:10.3f}")
        r = trial(0.0, dr, chase=True)
        print(f"{r['cmd']:>8s} {r['ep_reward']:11.1f} {r['aim_err_deg']:13.2f} {r['final_yaw']:10.3f}")


if __name__ == "__main__":
    main()
