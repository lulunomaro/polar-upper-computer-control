r"""Render armour-plate views in Isaac Lab for calibrating the *real* detector (step 1 of plan A).

The reference stack ships three trained YOLO detectors (see refs/rmcs_auto_aim_v2/models).  Rather
than training a CNN policy, plan A uses those pretrained detectors to measure what the perception
chain actually does -- and to replace the log-derived noise numbers in our DR with measured ones.

This script renders 640x640 (the detector's native input) views of a RM-style armour ring:
two emissive light bars flanking a dark panel, four plates on a 0.3205 m ring at 3-8 m, with the
camera on the muzzle.  Each render is saved as PNG plus a JSON of the ground-truth plate poses in
the camera frame, so the detector can be scored offline (calib_yolo_detector.py) without Isaac.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\probe_yolo_scene.py --out docs\_yolo_calib --headless --enable_cameras
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

THIS = Path(__file__).resolve().parent
REPO = THIS.parents[1]
sys.path.insert(0, str(THIS))

parser = argparse.ArgumentParser()
parser.add_argument("--out", default=str(REPO / "docs" / "_yolo_calib"))
parser.add_argument("--distances", default="3,4,5,6,7,8")
parser.add_argument("--spins_deg", default="0,22,45,67")
parser.add_argument("--ring_x", type=float, default=5.0)
parser.add_argument("--focal_mm", type=float, default=18.0)
parser.add_argument("--aperture_mm", type=float, default=20.955)
parser.add_argument("--size", type=int, default=640)

from isaaclab.app import AppLauncher  # noqa: E402

AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import numpy as np  # noqa: E402
import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.sensors.camera import Camera, CameraCfg  # noqa: E402
from isaaclab.sim import SimulationCfg, SimulationContext  # noqa: E402

RING_R = 0.3205
PLATE_H = 0.125
BAR_OFFSET = 0.045          # half distance between the two light bars
BAR_W, BAR_T = 0.022, 0.012
PANEL_W, PANEL_T = 0.060, 0.010
PLATE_Z = 0.35

_CUBOID = sim_utils.CuboidCfg


def spawn_box(path: str, size, color, emissive=None):
    mat = sim_utils.PreviewSurfaceCfg(diffuse_color=color)
    if emissive is not None:
        mat = sim_utils.PreviewSurfaceCfg(diffuse_color=color, emissive_color=emissive)
    cfg = _CUBOID(size=size, visual_material=mat)
    cfg.func(path, cfg)


def set_translate(path: str, vec) -> None:
    """Set the prim's translate op, reusing the one the spawner already created."""

    from pxr import Gf, UsdGeom

    import omni.usd

    stage = omni.usd.get_context().get_stage()
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
    for op in xf.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            op.Set(Gf.Vec3d(*vec))
            return
    xf.AddTranslateOp().Set(Gf.Vec3d(*vec))


def set_yaw(path: str, deg: float) -> None:
    """Add (or reuse) a rotateZ op so the plate box faces outward."""

    import omni.usd
    from pxr import UsdGeom

    stage = omni.usd.get_context().get_stage()
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
    for op in xf.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeRotateZ:
            op.Set(float(deg))
            return
    xf.AddRotateZOp().Set(float(deg))


def place_plates(ring_x: float, spin: float) -> None:
    """Put the four plates (two light bars + panel each) on the ring at the given spin angle."""

    for i in range(4):
        phi0 = i * math.pi / 2 + spin
        cx = ring_x + RING_R * math.cos(phi0)
        cy = RING_R * math.sin(phi0)
        set_translate(f"/World/ring/plate{i}/panel", (cx, cy, PLATE_Z))
        set_yaw(f"/World/ring/plate{i}/panel", math.degrees(phi0))
        for side, name in ((-1, "l"), (1, "r")):
            # the bar sits at ±45 mm along the plate tangent, i.e. offset in y before the yaw
            ox, oy = side * BAR_OFFSET, 0.0
            bx = cx + ox * -math.sin(phi0)
            by = cy + ox * math.cos(phi0)
            path = f"/World/ring/plate{i}/bar_{name}"
            set_translate(path, (bx, by, PLATE_Z))
            set_yaw(path, math.degrees(phi0))


def main() -> None:
    out_dir = Path(args.out)
    (out_dir / "images").mkdir(parents=True, exist_ok=True)
    distances = [float(v) for v in args.distances.split(",")]
    spins = [math.radians(float(v)) for v in args.spins_deg.split(",")]

    sim = SimulationContext(SimulationCfg(dt=0.01, device=args.device))
    dome = sim_utils.DomeLightCfg(intensity=250.0, color=(0.85, 0.9, 1.0))
    dome.func("/World/dome_light", dome)
    key = sim_utils.DistantLightCfg(intensity=700.0, color=(1.0, 0.98, 0.95),
                                    angle=12.0)
    key.func("/World/key_light", key)
    spawn_box("/World/ground", (200.0, 200.0, 0.1), (0.18, 0.20, 0.18))
    spawn_box("/World/backdrop", (0.2, 8.0, 2.4), (0.45, 0.5, 0.62))
    # reposition the backdrop behind the target: spawn at origin then move with a matrix op
    import omni.usd
    from pxr import UsdGeom, Gf

    stage = omni.usd.get_context().get_stage()
    set_translate("/World/backdrop", (args.ring_x + 1.6, 0.0, 1.2))

    # armour ring: 4 plates, each = 2 emissive bars + a dark panel
    for i in range(4):
        for side, name in ((-1, "l"), (1, "r")):
            spawn_box(f"/World/ring/plate{i}/bar_{name}", (BAR_T, BAR_W, PLATE_H),
                      (0.9, 0.1, 0.1), emissive=(9.0, 0.25, 0.25))
        spawn_box(f"/World/ring/plate{i}/panel", (PANEL_T, PANEL_W, PLATE_H), (0.72, 0.72, 0.74))
    place_plates(args.ring_x, 0.0)

    cam_cfg = CameraCfg(
        prim_path="/World/camera",
        update_period=0.0,
        height=args.size,
        width=args.size,
        data_types=["rgb"],
        spawn=sim_utils.PinholeCameraCfg(focal_length=args.focal_mm,
                                         horizontal_aperture=args.aperture_mm,
                                         clipping_range=(0.1, 100.0)),
    )
    camera = Camera(cam_cfg)
    sim.reset()

    f_px = args.focal_mm / args.aperture_mm * args.size
    records = []
    for dist in distances:
        cam_x = args.ring_x - dist
        # point the camera at the ring: set_world_poses_from_view removes any convention guessing
        # (a raw translate left the camera looking the wrong way and every render came out black)
        eye = torch.tensor([[cam_x, 0.0, PLATE_Z]], device=args.device)
        target = torch.tensor([[args.ring_x, 0.0, PLATE_Z]], device=args.device)
        camera.set_world_poses_from_view(eye, target)
        for spin in spins:
            place_plates(args.ring_x, spin)
            for _ in range(3):
                sim.step(render=True)
                camera.update(0.01)
            rgb = camera.data.output["rgb"]
            img = rgb[0].detach().cpu().numpy().astype(np.uint8)          # (H, W, 3/4)
            tag = f"d{dist:.1f}_s{int(math.degrees(spin)):03d}"
            np.save(out_dir / "images" / f"{tag}.npy", img[..., :3])
            plates = []
            for i in range(4):
                phi = i * math.pi / 2 + spin
                px = args.ring_x + RING_R * math.cos(phi)
                py = RING_R * math.sin(phi)
                centre = np.array([px - cam_x, py, 0.0])                 # camera-relative
                if centre[0] <= 0.5:
                    continue
                plates.append({
                    "index": i,
                    "cam_xyz": centre.tolist(),
                    "u_px": float(args.size / 2 + f_px * centre[1] / centre[0]),
                    "v_px": float(args.size / 2 - f_px * centre[2] / centre[0]),
                    "width_px": float(f_px * 0.135 / centre[0]),
                    "height_px": float(f_px * PLATE_H / centre[0]),
                })
            records.append({"tag": tag, "distance_m": dist,
                            "spin_deg": math.degrees(spin), "cam_x": cam_x,
                            "f_px": f_px, "size": args.size, "plates": plates})
    (out_dir / "ground_truth.json").write_text(json.dumps(records, indent=2), encoding="utf8")
    print(f"[calib] wrote {len(records)} renders to {out_dir}")


if __name__ == "__main__":
    main()
    app.close()
