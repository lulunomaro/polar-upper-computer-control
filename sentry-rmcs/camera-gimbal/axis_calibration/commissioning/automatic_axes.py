#!/usr/bin/env python3
"""Bounded encoder probes gated by a separate on-NUC passive camera observer."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path
import subprocess
import sys
import time

from axis_step import Probe, rclpy
DATA_ROOT = Path("/data")

def publish_status(path, value):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value, indent=2))
    tmp.replace(path)

def check_camera(path, reference_id=None, require_quality=True):
    value = json.loads(path.read_text())
    age = time.monotonic() - value["arrival_monotonic_s"]
    if not 0 <= age <= .3 or (require_quality and not value["valid"]):
        raise RuntimeError("camera stale or global image motion unreliable")
    if not require_quality and not 0 <= value.get("brightness", -1) <= 255:
        raise RuntimeError("camera brightness metadata invalid")
    if require_quality and reference_id is not None and value["reference_id"] != reference_id:
        raise RuntimeError("camera reference changed during motion")
    return value["reference_id"]

def check_pose(probe, bounds):
    state = probe.feedback()
    if state.output_enabled or state.output_active:
        raise RuntimeError("controller must initially be disabled")
    yl, yu, pl, pu = bounds
    for position, lower, upper in ((state.yaw, yl, yu), (state.pitch, pl, pu)):
        if not lower+.005 < position < upper-.005:
            raise RuntimeError("insufficient measured travel margin for small probe")
    return state

def check_stationary(samples):
    # One RPM is 0.105 rad/s; isolated RPM ticks do not imply meaningful motion.
    # Require encoder stability AND a near-zero median of fresh raw speed samples.
    for axis in (1, 2):
        angles, speeds = zip(*samples[axis])
        relative = [math.atan2(math.sin(x-angles[0]), math.cos(x-angles[0])) for x in angles]
        if max(relative)-min(relative) > 2.1*2*math.pi/8192 or \
                statistics.median(abs(v) for v in speeds) > .02 or max(map(abs, speeds)) > .22:
            raise RuntimeError("rig is not stationary over the observation window")

def wait_stationary(probe, bounds, stop):
    samples = {1: [], 2: []}
    last = {}
    start = time.monotonic()
    while time.monotonic()-start < .6:
        if stop.exists():
            raise RuntimeError("web stop requested")
        probe.spin(.004)
        check_pose(probe, bounds)
        for axis in (1, 2):
            stamp, motor = probe.motors[axis]
            if stamp != last.get(axis):
                samples[axis].append((motor.angle, motor.velocity))
                last[axis] = stamp
    if any(len(values) < 50 for values in samples.values()):
        raise RuntimeError("insufficient fresh stationary samples")
    check_stationary(samples)
    return check_pose(probe, bounds)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--directory", required=True)
    ap.add_argument("--step-rad", type=float, default=.012)
    ap.add_argument("--angle-kp", type=float, default=2.)
    ap.add_argument("--velocity-kp", type=float, default=.02/.024)
    ap.add_argument("--velocity-ki", type=float, default=0.)
    ap.add_argument("--velocity-max-iout", type=float, default=0.)
    ap.add_argument("--hold-seconds", type=float, default=1.0)
    ap.add_argument("--cap", type=float, default=.02)
    ap.add_argument("--direction", type=int, choices=(-1, 1), default=1)
    ap.add_argument("--settle-seconds", type=float, default=.6)
    ap.add_argument("--stay-at-destination", action="store_true")
    ap.add_argument("--record-camera-only", action="store_true",
                    help="encoder-guarded diagnostic only; image fit does not gate motion")
    ap.add_argument("--axes", choices=("yaw", "pitch"), nargs="+", default=["yaw", "pitch"])
    args = ap.parse_args()
    if not math.isfinite(args.velocity_ki) or not 0 <= args.velocity_ki <= .002 or \
            not math.isfinite(args.velocity_max_iout) or not 0 <= args.velocity_max_iout <= .01:
        raise SystemExit("Only bounded small motor-velocity integral is allowed")
    if not math.isfinite(args.settle_seconds) or not .6 <= args.settle_seconds <= 2:
        raise SystemExit("Settle must be between .6 and 2 seconds")
    if not math.isfinite(args.cap) or not .02 <= args.cap <= .12:
        raise SystemExit("Low-output cap must be between .02 and .12")
    if not math.isfinite(args.hold_seconds) or not 1 <= args.hold_seconds <= 4:
        raise SystemExit("Hold must be between 1 and 4 seconds")
    if not math.isfinite(args.step_rad) or not .012 <= args.step_rad <= math.pi/18 + 1e-9:
        raise SystemExit("Step must be between .012 rad and 10 degrees")
    ramp_seconds = max(.8, args.step_rad/.25)
    return_seconds = max(1., args.step_rad/.25)
    return_start = .6 + ramp_seconds + args.hold_seconds
    duration = return_start + (0 if args.stay_at_destination else return_seconds) + args.settle_seconds
    motion_limit = max(.03, args.step_rad+math.radians(2))
    if not math.isfinite(args.angle_kp) or not 2 <= args.angle_kp <= 4:
        raise SystemExit("Angle gain must be between 2 and 4")
    if not math.isfinite(args.velocity_kp) or not .05 <= args.velocity_kp <= 1:
        raise SystemExit("Velocity gain must be between .05 and 1")
    directory = Path(args.directory)
    directory.mkdir(parents=True, exist_ok=True)
    camera = directory / "camera_status.json"
    stop = DATA_ROOT / "automatic.stop"
    rclpy.init()
    probe = Probe()
    watchdog = None
    original_gains = {}
    result = {"complete": False, "pid_updated": False, "cap_equivalent": args.cap,
              "reference_step_rad": args.step_rad*args.direction, "hold_seconds": args.hold_seconds,
              "settle_seconds": args.settle_seconds, "motion_limit_rad": motion_limit,
              "ramp_seconds": ramp_seconds, "steps": []}
    result["camera_quality_gates_motion"] = not args.record_camera_only
    try:
        probe.spin(.5)
        board, layout, cap = probe.get("sentry_bridge", ["board_serial", "motor_layout",
                                                       "motor_command_torque_limit"])
        if board != "D4-B14D-9BA6-62BD-82C8-8C87-0F94" or layout != "camera_gimbal" or not args.cap <= cap <= 2.223:
            raise RuntimeError("wrong board/profile or bridge cap")
        names = ["angle_feedback_source", "velocity_feedback_source", "yaw_travel_limit_enabled",
                 "bench_init_at_current_position", "yaw_lower_limit", "yaw_upper_limit",
                 "pitch_lower_limit", "pitch_upper_limit"]
        source, velocity_source, limited, anchor, yl, yu, pl, pu = probe.get("gimbal_controller", names)
        if source != "motor" or velocity_source != "motor" or not limited or not anchor:
            raise RuntimeError("bounded encoder bench initialization unavailable")
        if not 0 < yu - yl <= math.pi/2 or not 0 < pu - pl <= math.pi/2:
            raise RuntimeError("travel bounds unavailable")
        gain_names = [f"{axis}_{loop}_kp" for axis in ("yaw", "pitch") for loop in ("angle", "velocity")]
        gain_names += ["yaw_angle_max_out", "pitch_angle_max_out"]
        gain_names += ["max_torque_slew_nm_s", "yaw_max_torque_slew_nm_s"]
        gain_names += ["max_gimbal_torque", "yaw_velocity_max_out", "pitch_velocity_max_out", "rc_reference_max_lead_rad", "rc_yaw_angle_max_out", "max_abs_feedback_vel"]
        gain_names += [f"{axis}_velocity_{field}" for axis in ("yaw", "pitch")
                       for field in ("ki", "max_iout")]
        original_gains = dict(zip(gain_names, probe.get("gimbal_controller", gain_names)))
        for axis in dict.fromkeys(args.axes):
            motor_id = 1 if axis == "yaw" else 2
            if stop.exists():
                raise RuntimeError("web stop requested")
            check_pose(probe, (yl, yu, pl, pu))
            # Let a hand leave the camera without making the operator time a reply.
            ready_start = None
            wait_start = time.monotonic()
            while True:
                if stop.exists():
                    raise RuntimeError("web stop requested")
                probe.spin(.02)
                probe.feedback()
                try:
                    reference_id = check_camera(camera, require_quality=not args.record_camera_only)
                    if ready_start is None:
                        ready_start = time.monotonic()
                    if time.monotonic()-ready_start >= .5:
                        break
                except (OSError, ValueError, RuntimeError):
                    ready_start = None
                if time.monotonic()-wait_start > 10:
                    raise RuntimeError("camera did not become stable; outputs remain off")
            # Do not use the pre-wait pose if the operator moved the rig meanwhile.
            state = wait_stationary(probe, (yl, yu, pl, pu), stop)
            baseline = {i: probe.motors[i][1].angle for i in (1, 2)}
            start_angle = state.yaw if axis == "yaw" else state.pitch
            lower, upper = (yl, yu) if axis == "yaw" else (pl, pu)
            destination = start_angle+args.direction*args.step_rad
            if not lower+.035 < destination < upper-.035:
                raise RuntimeError("requested probe destination lacks travel margin")
            probe.max_command = 0.0
            probe.params({"enable_output": False, "bench_no_rc": True, "bench_sw_sc": 3,
                          "require_arm_cycle": False,
                          "rc_reference_max_lead_rad": args.step_rad + .025,
                          "rc_yaw_angle_max_out": .4,
                          "max_abs_feedback_vel": .8,
                          "max_torque_slew_nm_s": 2.0,
                          "yaw_max_torque_slew_nm_s": 2.0,
                          "yaw_output_sign": 1.0 if axis == "yaw" else 0.0,
                          "pitch_output_sign": 1.0 if axis == "pitch" else 0.0,
                          "max_gimbal_torque": args.cap, f"{axis}_velocity_max_out": args.cap,
                          f"{axis}_velocity_kp": args.velocity_kp,
                          f"{axis}_velocity_ki": args.velocity_ki,
                          f"{axis}_velocity_max_iout": args.velocity_max_iout,
                          f"{axis}_angle_kp": args.angle_kp, f"{axis}_angle_max_out": .4})
            # Same independent five-second closer as the existing single-axis probe.
            watchdog = subprocess.Popen([sys.executable, str(Path(__file__).with_name("axis_step.py")),
                                         "--watchdog", "--watchdog-seconds", str(duration+1)])
            probe.params({"enable_output": True})
            t0 = time.monotonic()
            step = {"axis": axis, "start_monotonic_s": t0, "baseline_angle": baseline[motor_id],
                    "angle_kp": args.angle_kp, "velocity_kp": args.velocity_kp,
                    "velocity_ki_per_cycle": args.velocity_ki,
                    "velocity_max_iout": args.velocity_max_iout}
            result["steps"].append(step)
            print(f"START {axis}: current-pose hold, {args.step_rad*args.direction:+} rad, stay={args.stay_at_destination}, cap {args.cap}", flush=True)
            publish_status(DATA_ROOT / "automatic_state.json", {
                "phase": axis, "running": True, "session": directory.name,
                "step_deg": math.degrees(args.step_rad), "cap_equivalent": args.cap})
            max_delta = 0.0
            active_seen = False
            while time.monotonic() - t0 < duration:
                probe.spin(.008)
                if stop.exists():
                    raise RuntimeError("web stop requested")
                check_camera(camera, reference_id, require_quality=not args.record_camera_only)
                state = probe.feedback()
                elapsed = time.monotonic() - t0
                if state.output_active:
                    active_seen = True
                elif active_seen or elapsed > .75:
                    raise RuntimeError("controller inactive/faulted/user stopped")
                if probe.max_command > args.cap+1e-6:
                    raise RuntimeError("command exceeded small-output cap")
                for i, (_, motor) in probe.motors.items():
                    if abs(motor.raw_current) > 1500:
                        raise RuntimeError(f"CAN1 ID {i}: raw current {motor.raw_current} exceeds 1500")
                    delta = math.atan2(math.sin(motor.angle-baseline[i]), math.cos(motor.angle-baseline[i]))
                    allowed_delta = motion_limit if i == motor_id else .03
                    if abs(delta) > allowed_delta or abs(motor.velocity) > 1.0:
                        raise RuntimeError(f"CAN1 ID {i}: displacement {delta:.5f}/{allowed_delta:.5f} rad, "
                                           f"raw speed {motor.velocity:.5f}/1.0 rad/s exceeds probe guard")
                    if i == motor_id:
                        if args.direction*delta < -.004:
                            raise RuntimeError("encoder moved opposite commanded direction")
                        max_delta = max(max_delta, abs(delta))
                if elapsed < .6:
                    offset = 0.
                elif elapsed < .6+ramp_seconds:
                    offset = args.step_rad*(elapsed-.6)/ramp_seconds
                elif elapsed < return_start or args.stay_at_destination:
                    offset = args.step_rad
                elif elapsed < return_start+return_seconds:
                    offset = args.step_rad*(return_start+return_seconds-elapsed)/return_seconds
                else:
                    offset = 0.
                offset *= args.direction
                probe.signal(axis, start_angle+offset, True)
                probe.samples.append([time.monotonic(), "reference_offset", motor_id, "", offset])
            expected_delta = args.direction*args.step_rad if args.stay_at_destination else 0.0
            actual_delta = probe.motors[motor_id][1].angle-baseline[motor_id]
            if max_delta < .004:
                raise RuntimeError("No measurable motor response")
            if abs(actual_delta-expected_delta) > math.radians(2):
                raise RuntimeError(f"Motor did not reach requested endpoint: delta={actual_delta:.5f}, expected={expected_delta:.5f}")
            probe.params({"enable_output": False})
            probe.signal(axis, 0., False)
            probe.params({"yaw_output_sign": 0., "pitch_output_sign": 0.,
                          "bench_no_rc": False, "require_arm_cycle": True,
                          f"{axis}_velocity_kp": original_gains[f"{axis}_velocity_kp"],
                          f"{axis}_velocity_max_out": original_gains[f"{axis}_velocity_max_out"],
                          f"{axis}_velocity_ki": original_gains[f"{axis}_velocity_ki"],
                          f"{axis}_velocity_max_iout": original_gains[f"{axis}_velocity_max_iout"],
                          "max_gimbal_torque": original_gains["max_gimbal_torque"],
                          "rc_reference_max_lead_rad": original_gains["rc_reference_max_lead_rad"],
                          "rc_yaw_angle_max_out": original_gains["rc_yaw_angle_max_out"],
                          "max_abs_feedback_vel": original_gains["max_abs_feedback_vel"],
                          "max_torque_slew_nm_s": original_gains["max_torque_slew_nm_s"],
                          "yaw_max_torque_slew_nm_s": original_gains["yaw_max_torque_slew_nm_s"],
                          f"{axis}_angle_kp": original_gains[f"{axis}_angle_kp"],
                          f"{axis}_angle_max_out": original_gains[f"{axis}_angle_max_out"]})
            step.update(end_monotonic_s=time.monotonic(), max_encoder_delta_rad=max_delta,
                        max_command_equivalent=probe.max_command,
                        end_encoder_delta_rad=probe.motors[motor_id][1].angle-baseline[motor_id])
            watchdog.wait(timeout=duration+5)
            watchdog = None
            print(f"END {axis}: max encoder displacement {math.degrees(max_delta):.3f} deg", flush=True)
            probe.spin(.3)
        result["complete"] = True
    except Exception as exc:
        result["error"] = str(exc)
        if result["steps"] and "end_monotonic_s" not in result["steps"][-1]:
            result["steps"][-1].update(end_monotonic_s=time.monotonic(), aborted=True)
        print(f"STOP: {exc}", flush=True)
    finally:
        try:
            probe.params({"enable_output": False})
            for axis in ("yaw", "pitch"):
                probe.signal(axis, 0., False)
            probe.params({"yaw_output_sign": 0., "pitch_output_sign": 0.,
                          "bench_no_rc": False, "bench_sw_sc": -1, "require_arm_cycle": True,
                          **original_gains})
            probe.spin(.1)
            # Missing CAN feedback must not mask the original abort or suppress its report.
            result["outputs_off_confirmed"] = probe.get("gimbal_controller", ["enable_output"])[0] is False
        finally:
            if watchdog is not None:
                try:
                    watchdog.wait(timeout=duration+5)
                except subprocess.TimeoutExpired:
                    # Saving the abort must never depend on a helper exiting promptly.
                    result["watchdog_error"] = "closer process did not exit by deadline"
                    if result.get("outputs_off_confirmed"):
                        watchdog.terminate()
                        watchdog.wait(timeout=3)
            (directory / "probe_result.json").write_text(json.dumps(result, indent=2))
            publish_status(DATA_ROOT / "automatic_state.json", {
                "phase": "completed" if result["complete"] else "stopped", "running": False,
                "session": directory.name, **result})
            with (directory / "motors.csv").open("w", newline="") as handle:
                writer = csv.writer(handle)
                writer.writerow(["monotonic_s", "kind", "motor_id", "online", "angle_rad", "velocity_rad_s",
                                 "raw_ecd", "raw_rpm", "raw_current", "ax", "ay", "az", "gx", "gy", "gz",
                                 "command_equivalent"])
                writer.writerows(probe.samples)
            probe.node.destroy_node()
            rclpy.shutdown()

if __name__ == "__main__":
    main()
