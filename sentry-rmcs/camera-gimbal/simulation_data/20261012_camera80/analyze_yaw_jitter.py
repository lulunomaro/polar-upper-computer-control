"""Reproduce passive-log statistics; effort replay is not a closed-loop test."""
import csv
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent


def main():
    with (ROOT / 'yaw_jitter_baseline_20261013.csv').open(newline='') as handle:
        rows = list(csv.DictReader(handle))
    active = [r for r in rows if r['active'] == 'True']
    t = np.array([float(r['receipt_monotonic_s']) for r in active])
    # User reported a stationary target. Exclude acquisition transient, not outliers.
    keep = t >= t[0] + 2.0
    grid = np.arange(t[keep][0], t[-1], 0.01)
    signals = {
        key: np.interp(grid, t, [float(r[key]) for r in active])
        for key in ('yaw', 'ref_yaw', 'yaw_velocity')
    }
    spectrum = np.abs(np.fft.rfft(signals['yaw'] - signals['yaw'].mean()))
    frequencies = np.fft.rfftfreq(len(grid), 0.01)
    band = (frequencies >= 0.5) & (frequencies <= 15)
    peak = float(frequencies[np.where(band)[0][np.argmax(spectrum[band])]])
    error = signals['ref_yaw'] - signals['yaw']
    # Same recorded input, proportional terms only. Excludes integral, slew and
    # plant response; the new gains cannot be physically validated by this replay.
    replay = {}
    for name, angle_gain, velocity_gain in [('baseline', 4.0, 0.4), ('candidate', 2.0, 0.16)]:
        effort = velocity_gain * (np.clip(angle_gain * error, -2.0, 2.0) - signals['yaw_velocity'])
        replay[name] = dict(angle_kp=angle_gain, velocity_kp=velocity_gain,
                            proportional_effort_rms=float(np.sqrt(np.mean(effort ** 2))),
                            proportional_effort_std=float(effort.std()))
    result = dict(
        source='yaw_jitter_baseline_20261013.csv', rows=len(rows),
        active_rows=len(active), active_duration_s=float(t[-1] - t[0]),
        operator_report='stationary-board yaw jitter reproduced, then web output stopped',
        analysis=dict(skip_acquisition_s=2.0, interpolation_step_s=0.01,
                      dominant_yaw_frequency_hz=peak,
                      yaw_peak_to_peak_deg=float(np.ptp(signals['yaw']) * 180 / np.pi),
                      reference_peak_to_peak_deg=float(np.ptp(signals['ref_yaw']) * 180 / np.pi),
                      velocity_std_rad_s=float(signals['yaw_velocity'].std())),
        same_input_proportional_replay=replay,
        replay_limitations='Drive-equivalent approximation, not actual torque/current or a new closed-loop trajectory; excludes integral and slew.',
        findings=['The reference oscillates as well as the motor angle.',
                  'Reducing yaw gains is a damping candidate; PID is not established as the sole root cause.'],
        unresolved=['Camera/IMU time alignment', 'Current camera intrinsics/extrinsics verification',
                    'Lightweight plant inertia/friction and voltage-to-torque mapping'],
        candidate_deployed=True, physical_retest_completed=False,
        output_enabled_after_deployment=False,
    )
    (ROOT / 'yaw_jitter_analysis.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result['analysis'], indent=2))


if __name__ == '__main__':
    main()
