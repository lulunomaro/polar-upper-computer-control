# NUC auto-aim source overlay

The `src/` tree contains only the eleven source files that differ between the
`polarbear/rmcs-autaim:1.5` image and the NUC's working `aa_cam` container on
2026-09-25. It preserves the previously tested single-armor, stream and
diagnostic changes, plus the multi-armor EKF first-pass fix in
`tracker.cpp` and `model/robot.cpp`. `fire_control.cpp` holds the predicted
robot center instead of steering to a virtual plate-window boundary when
`attack_preaim` is false. The incremental EKF change is also
reviewable in `../patches/multi_ekf_recovery_20260925.patch`.

`../sync_autoaim_overrides_on_nuc.sh` compares the overlay with the container,
copies changed files, builds `rmcs_auto_aim_v2`, and restarts `aa_cam` only
when the source or container generation changes. `boot_all.sh` invokes it
before restoring the web stream. Build failures are reported and do not
restart the container. The default gimbal `enable_output=false` is unchanged.

The overlay was compiled against the NUC's ROS Jazzy workspace. A single
physical armor board was available for the first live test, so simultaneous
two-board association and plate switching still require a dedicated test.
