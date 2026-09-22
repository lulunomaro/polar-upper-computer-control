r"""Feasibility probe: how fast can this box (RTX 3060 12 GB) render the auto-aim scene?

The state-based policy is finished (docs/AUTOAIM_DELIVERY.md).  The one remaining reading of the
task -- "the model aims through *visual* recognition", i.e. raw pixels instead of the
detector/PnP/tracker output -- needs rendering throughput before anything else: a CNN policy is
only trainable if N environments at HxW render fast enough to feed PPO.

Per environment this spawns a ground plane, a backdrop and four 0.135 x 0.125 m plates (the probe
only needs the *prim count* to be representative -- the exact plate placement does not change the
render cost), plus one 64x64 pinhole camera.  Cameras are batched through a single Camera sensor
with a regex prim path, which is how Isaac Lab renders N viewpoints.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\probe_vision_throughput.py --num_envs 256 --steps 300
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

THIS = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS))

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=256)
parser.add_argument("--steps", type=int, default=300)
parser.add_argument("--width", type=int, default=64)
parser.add_argument("--height", type=int, default=64)
parser.add_argument("--spacing", type=float, default=9.0)
parser.add_argument("--budget_msteps", type=float, default=100.0,
                    help="PPO budget in millions of env-steps for the wall-clock projection")
parser.add_argument("--no_plates", action="store_true", help="render an empty scene (upper bound)")

from isaaclab.app import AppLauncher  # noqa: E402

AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.sensors.camera import Camera, CameraCfg  # noqa: E402
from isaaclab.sim import SimulationCfg, SimulationContext  # noqa: E402


def main() -> None:
    sim = SimulationContext(SimulationCfg(dt=0.01, device=args.device))
    # NOTE: GroundPlaneCfg pulls a USD from the Omniverse CDN, which this box cannot reach; the
    # workspace rules say to build local colliders instead.  A big local cuboid does the job.
    ground = sim_utils.CuboidCfg(
        size=(200.0, 200.0, 0.1),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.25, 0.28, 0.25)),
        collision_props=sim_utils.CollisionPropertiesCfg(),
    )
    ground.func("/World/ground", ground)

    if not args.no_plates:
        plate = sim_utils.CuboidCfg(
            size=(0.012, 0.135, 0.125),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.85, 0.15, 0.15)),
            collision_props=sim_utils.CollisionPropertiesCfg(),
        )
        backdrop = sim_utils.CuboidCfg(
            size=(0.2, 6.0, 1.2),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.35, 0.35, 0.38)),
        )
        for i in range(args.num_envs):
            backdrop.func(f"/World/envs/env_{i}/backdrop", backdrop)
            for j in range(4):
                plate.func(f"/World/envs/env_{i}/plate_{j}", plate)

    cam_cfg = CameraCfg(
        prim_path="/World/envs/env_.*/camera",
        update_period=0.0,
        height=args.height,
        width=args.width,
        data_types=["rgb"],
        spawn=sim_utils.PinholeCameraCfg(focal_length=18.0, clipping_range=(0.1, 100.0),
                                         horizontal_aperture=20.955),
    )
    camera = Camera(cam_cfg)
    sim.reset()
    for _ in range(5):                       # warm-up: shaders / RTX pipeline
        sim.step(render=True)
        camera.update(0.01)

    t0 = time.perf_counter()
    rgb = None
    for _ in range(args.steps):
        sim.step(render=True)
        camera.update(0.01)
        rgb = camera.data.output["rgb"]
    wall = time.perf_counter() - t0
    steps_per_s = args.steps / wall
    env_steps_per_s = steps_per_s * args.num_envs
    px = args.width * args.height
    print(f"[vision] envs={args.num_envs} {args.width}x{args.height} "
          f"plates={'no' if args.no_plates else 'yes'} "
          f"-> {steps_per_s:,.0f} control steps/s, {env_steps_per_s:,.0f} env-steps/s, "
          f"{env_steps_per_s * px / 1e6:,.1f} Mpixel/s")
    if rgb is not None:
        print(f"[vision] rgb tensor {tuple(rgb.shape)} dtype {rgb.dtype} "
              f"device {rgb.device}")
    hours = args.budget_msteps * 1e6 / max(env_steps_per_s, 1.0) / 3600.0
    print(f"[vision] {args.budget_msteps:.0f}M env-steps would take {hours:.1f} h of pure "
          f"rendering at this rate (PPO updates add on top)")


if __name__ == "__main__":
    main()
    app.close()
