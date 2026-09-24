# Replaying the real traces through the policy: the plumbing works, the frame convention does not

`build_artifacts/aa_trace*.csv` (archived on this branch: `t, yaw, pitch, yaw_vel, ref_yaw, ref_pitch,
aim_mode, mode, out_active, err, dx, dy, dz, ctrl, ff_yaw`, ~100 Hz, ~11.7k rows per round) is the first
real *stream* this workstream can drive the policy with, so `scripts/replay_real_trace.py` runs the
exported actor over it exactly the way the deployment bridge would (shared `ObservationBuilder`, threaded
GRU hidden state, ballistic solve, safety wrapper, nothing commanded).  Goal §27's shadow mode, replayed
offline.

## What came out

| trace | rows | upstream valid | mean abs correction | p95 | max | fire requests |
|---|---|---|---|---|---|---|
| `aa_trace_ab3_post` | 11769 | 0.63 | 0.316 m | **0.500 m** | 0.500 m | **0** |
| `aa_trace_gpu4_post` | 11788 | 0.48 | 0.266 m | 0.498 m | 0.500 m | 2 |
| `aa_trace_closed_loop_latest` | 11600 | 0.60 | 0.275 m | 0.443 m | 0.500 m | 0 |

The policy asks for corrections pinned at the 0.5 m clamp for a large part of the stream and **almost
never requests fire**.  In the twin the same actor's mean abs correction is 0.16 m with a p95 around
0.3 m, so this is not the actor's normal behaviour.

The plumbing itself is fine: 35k replay steps, no NaN, no safety fallback, hidden-state norm bounded below
1.0 throughout.

## Diagnosis: the trace's position frame is not the actor's observation contract

Channel-by-channel comparison of the observation the replay builds against the twin's own
(`scripts/diag_obs_channels.py`, spin 10 rad/s, base `ring_track`):

| channel | twin mean | real-trace mean | comment |
|---|---|---|---|
| `meas_x` | **+0.393** | **-0.064** | the target sits *ahead* in the twin, *behind/left* in the trace |
| `meas_y` | -0.000 | -0.044 | |
| `meas_z` | +0.035 | **-0.062** | below the muzzle |
| `valid` | 0.327 | 0.635 | the real stream is *more* valid than training |
| `age` | 0.349 | 0.218 | |
| `prev_dx` | -0.035 | -0.277 | the actor is fighting the wrong geometry |

The trace's `dx, dy, dz` (e.g. `-0.69, -0.36, -0.63`, |p| ~ 1 m, with `yaw = -0.63 rad`) is **not** the
muzzle-centred `+x` forward frame the actor was trained on.  A quick check of the identity the bridge's
own code documents (`yaw_world = atan2(dy, dx)`, `ref_yaw = yaw + wrap(yaw_world - att.yaw)`) does not
hold on these rows either -- so the archived columns are either in another frame (gimbal/bore, IMU) or
include offsets that are not documented in the manifest.  Feeding them as if they were the contract frame
makes the ring centre land in the wrong place, which is exactly the saturated correction the replay
shows.

## What this means, and what is needed

* **Do not read the replay as a robustness verdict yet.**  As it stands it measures the frame mismatch,
  not the policy.  The saturated corrections and the silent trigger are the *expected* consequence of
  asking the actor to aim 1 m behind itself.
* **The fix is a documented transform, not a policy change.**  Either the archive carries (or can carry)
  the measurement in the muzzle-centred frame the contract specifies, or the frame and the inter-frame
  offsets have to be recovered from the recording configuration (`sentry_adapter` sources, the
  `compute_target` convention, the mount rotation) and applied in one place, with a test.
* **A cheap regression check exists**: replay two rounds that differ only in a known parameter (the
  archive has `*_pre`/`*_post` pairs, e.g. `aa_trace_gpu3_pre/post`, `aa_trace_ff2_pre/post`) and require
  the policy's correction *sign* to agree between them; a wrong frame flips it.
* Everything else about the replay path is ready: 35k steps of real data ran through the actor, the
  builder, the ballistic solver and the safety wrapper without a single numerical failure, and the
  script writes the observation matrix so the channel comparison above is reproducible in one command.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/replay_real_trace.py --trace ../build_artifacts/aa_trace_ab3_post.csv \
    --onnx exports/actor_v47_warmfire_s5.onnx --base-lead ring_track \
    --obs-out evaluation/reports/real_trace_obs.npy
```
