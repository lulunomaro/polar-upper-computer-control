# Polar Upper Computer Control

RMCS-based migration of the PolarBear RoboMaster sentry electrical-control
stack from an all-in-one C board to a Dockerized NUC upper computer.

## Layout

- `sentry-rmcs/` — ROS 2 workspace, Docker runtime, C-board firmware package,
  safety runbooks, release packaging, and tuning tools.
- `sentry-rmcs/docs/SAFETY_BRINGUP.md` — mandatory power-up and sign-check
  procedure before enabling gimbal closed-loop output.
- `sentry-rmcs/docs/AIM_SAFETY.md` — target-loss and auto-aim safety design.
- `CHANGELOG.md` — chronological record of behavior changes.

## Current safety state

- `enable_output: false` by default.
- Docker starts only `bridge,imu,referee` by default.
- Container restart policy defaults to `no`.
- First closed-loop torque ceiling is `0.05`.
- IMU axis mapping and unified feedback frame are implemented.

## Repository

Private GitHub repository:
[`lulunomaro/polar-upper-computer-control`](https://github.com/lulunomaro/polar-upper-computer-control)