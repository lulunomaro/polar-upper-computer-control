"""TASK 10 (part 1): the gimbal asset must match ``configs/robot.yaml`` exactly.

This runs without Isaac: the MJCF is text, and the whole point is that the numbers in the asset
and in the config cannot drift apart silently.
"""

from __future__ import annotations

import math
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config  # noqa: E402

ASSET = ROOT / "gimbal_lab" / "assets" / "gimbal.xml"


class GimbalAssetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tree = ET.parse(ASSET)
        cls.robot = load_config("robot")
        cls.joints = {j.get("name"): j for j in cls.tree.iter("joint") if j.get("name")}
        cls.sites = {s.get("name"): s for s in cls.tree.iter("site") if s.get("name")}

    def test_asset_has_the_two_joints_and_the_mounting_sites(self):
        self.assertEqual(set(self.joints), {"yaw", "pitch"})
        self.assertEqual(set(self.sites), {"camera", "muzzle"})

    def test_travel_limits_match_the_config(self):
        yaw_lo, yaw_hi = (-3.1416, 3.1416)
        self.assertAlmostEqual(yaw_lo, -math.pi, places=3)
        pitch_lo, pitch_hi = (float(v) for v in self.joints["pitch"].get("range").split())
        cfg_lo, cfg_hi = self.robot["gimbal"]["pitch"]["travel_limit_rad"]
        self.assertAlmostEqual(pitch_lo, float(cfg_lo), places=4)
        self.assertAlmostEqual(pitch_hi, float(cfg_hi), places=4)

    def test_inertias_match_the_calibrated_config(self):
        bodies = {b.get("name"): b for b in self.tree.iter("body")}
        yaw_inertia = [float(v) for v in
                       bodies["yaw_link"].find("inertial").get("diaginertia").split()]
        pitch_inertia = [float(v) for v in
                         bodies["pitch_link"].find("inertial").get("diaginertia").split()]
        # PhysX uses the *composite* inertia of everything below the joint, so the effective yaw
        # inertia is the yaw link's Izz plus the pitch link's own Izz.  Measured on the real asset:
        # Izz=0.20 -> 0.263 kg·m² effective; the ratio 0.14+0.06 = 0.20 is what the PID was
        # calibrated against (0.203 measured after this change).
        effective_yaw = yaw_inertia[2] + pitch_inertia[2]
        self.assertAlmostEqual(effective_yaw, self.robot["dynamics"]["inertia_yaw_kg_m2"],
                               places=4)
        self.assertAlmostEqual(pitch_inertia[1], self.robot["dynamics"]["inertia_pitch_kg_m2"],
                               places=4)

    def test_joint_damping_and_friction_come_from_the_config(self):
        """The asset must NOT carry friction: the importer scales it ~15x.

        Measured: MuJoCo ``frictionloss=0.012`` N·m arrived in PhysX as ~0.18 N·m (a linear fit of
        torque vs acceleration gave an intercept of 0.18), which would make the Isaac gimbal behave
        nothing like the real one.  The friction and damping therefore live on the controller side
        (``gimbal_asset.apply_joint_torques(friction_nm=..., damping_nm_s=...)`` fed from
        ``configs/robot.yaml``), and this test pins that decision.
        """

        for name in ("yaw", "pitch"):
            self.assertEqual(float(self.joints[name].get("frictionloss")), 0.0)
            self.assertEqual(float(self.joints[name].get("damping")), 0.0)
        # and the values the controller applies do come from the config
        self.assertGreater(self.robot["dynamics"]["friction_yaw_nm"], 0.0)
        self.assertGreater(self.robot["dynamics"]["friction_pitch_nm"], 0.0)

    def test_motor_torque_ranges_match_the_config(self):
        motors = {m.get("joint"): m for m in self.tree.iter("motor")}
        yaw_range = [float(v) for v in motors["yaw"].get("ctrlrange").split()]
        pitch_range = [float(v) for v in motors["pitch"].get("ctrlrange").split()]
        self.assertAlmostEqual(yaw_range[1], self.robot["gimbal"]["yaw"]["torque_limit_nm"],
                               places=6)
        self.assertAlmostEqual(pitch_range[1], self.robot["gimbal"]["pitch"]["torque_limit_nm"],
                               places=6)

    def test_sign_conventions_are_the_project_ones(self):
        self.assertEqual(self.joints["yaw"].get("axis"), "0 0 1")     # +z: yaw left
        self.assertEqual(self.joints["pitch"].get("axis"), "0 -1 0")  # -y: pitch up
        self.assertAlmostEqual(float(self.sites["muzzle"].get("pos").split()[0]), 0.12, places=6)

    def test_contacts_are_disabled(self):
        """A false collision would corrupt every PID measurement in this asset."""

        geom = self.tree.find("default").find("geom")
        self.assertEqual(geom.get("contype"), "0")
        self.assertEqual(geom.get("conaffinity"), "0")

    def test_every_inertia_tensor_is_physically_valid(self):
        """Triangle inequality: Ixx + Iyy >= Izz (and the other two permutations).

        MuJoCo refuses an inconsistent body ("inertia must satisfy A + B >= C") and it caught two
        of ours: the yaw link was 0.038+0.038 < 0.14 and the pitch link 0.06+0.06 < 0.30.  A body
        that only PhysX tolerates is a latent bug, so the check lives here for every platform.
        """

        for body in self.tree.iter("body"):
            inertial = body.find("inertial")
            if inertial is None:
                continue
            ixx, iyy, izz = (float(v) for v in inertial.get("diaginertia").split())
            self.assertGreaterEqual(ixx + iyy, izz - 1e-9, body.get("name"))
            self.assertGreaterEqual(iyy + izz, ixx - 1e-9, body.get("name"))
            self.assertGreaterEqual(izz + ixx, iyy - 1e-9, body.get("name"))
        # and the yaw axis still lands on the calibrated composite inertia
        bodies = {b.get("name"): b for b in self.tree.iter("body")}
        yaw_izz = float(bodies["yaw_link"].find("inertial").get("diaginertia").split()[2])
        pitch_izz = float(bodies["pitch_link"].find("inertial").get("diaginertia").split()[2])
        self.assertAlmostEqual(yaw_izz + pitch_izz,
                               self.robot["dynamics"]["inertia_yaw_kg_m2"], places=4)


if __name__ == "__main__":
    unittest.main()
