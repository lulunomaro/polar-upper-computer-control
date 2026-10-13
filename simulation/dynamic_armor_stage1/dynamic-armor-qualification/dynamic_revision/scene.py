"""New kinematic-target fixture; reuse frozen v4 optics/physical plate geometry."""
from __future__ import annotations
from dataclasses import asdict
import xml.etree.ElementTree as ET
from benchmark.scene import create_scene as _base_create_scene, corrupt_image, ROSTER
from rm_match.contracts import Command
from .motion import PLATE_LABELS, TARGET_ID, motion_spec, sample_at_ns


def create_scene(case):
    spec = motion_spec(case)
    xml, spawns, actual, nominal, visual = _base_create_scene(case)
    root = ET.fromstring(xml)
    target = root.find(f'.//body[@name="{TARGET_ID}__robot"]')
    if target is None or target.find(f'joint[@name="{TARGET_ID}__base_z"]') is not None:
        raise ValueError("Expected fresh original target body")
    # The slide moves the entire target including its chassis, gimbal, every
    # rendered armor mesh/light and each actual judge collision box together.
    ET.SubElement(target, "joint", name=TARGET_ID+"__base_z", type="slide",
                  axis="0 0 1", damping="0", limited="false")
    for index, label in enumerate(PLATE_LABELS):
        body = target.find(f'body[@name="{TARGET_ID}__visual_{label}"]')
        collider = body.find(f'geom[@name="{TARGET_ID}__armor_{label}"]') if body is not None else None
        if body is None or collider is None:
            raise ValueError("Expected collider inside complete visual body: " + label)
        x,y,z = map(float,body.get("pos").split())
        if abs(z-spec.plate_local_z_m)>1e-12:
            raise ValueError("Unexpected original armor mounting height")
        z += spec.plate_height_offsets_m[index]
        body.set("pos",f"{x:.17g} {y:.17g} {z:.17g}")
    # World contact geometry stays as authored. No silhouette, size, luminance,
    # filtering, target-controller gains or source thresholds are changed.
    visual = dict(visual, dynamic_fixture=dict(schema="rmcs-dynamic-motion-v1",
        motion=asdict(spec), target_control="externally_prescribed_kinematic",
        plate_order=list(PLATE_LABELS), whole_body_lift=True,
        target_zero_locked_joints=["base_x","base_y","gimbal_yaw","gimbal_pitch"],
        target_analytic_joints=["base_yaw","base_z"],
        own_red_sentry_dynamics="unchanged",
        angle="theta0 + omega_mean*t + amplitude/(2*pi*f)*(cos(phi)-cos(2*pi*f*t+phi))",
        frozen_base_geometry=True,
        death_motion="prescribed motion continues through target death/respawn; referee eligibility unchanged",
        collision="base swept rotating boxes use the same before/after physical geom poses as rendered state"))
    return ET.tostring(root,encoding="unicode"),spawns,actual,nominal,visual


def desired_rate(case, t):
    """Compatibility telemetry only; the plant itself uses integer steps."""
    return sample_at_ns(motion_spec(case),round(t*1_000_000_000))["omega_rad_s"]


def target_command(sim, case):
    """No target torque servo: trajectory is imposed by DynamicBenchSimulation."""
    if sim.motion_spec != motion_spec(case):
        raise ValueError("Target command case disagrees with plant trajectory")
    return Command()
