# One physical muzzle across aim branches

This follow-up is based on candidate commit
`40f7af130d076bcabab98613bd66745f81c7f643`. It preserves prior evidence and does
not reinterpret its scores. The fixed official upstream is
`4f4340956a989b0d3ecd4fbd94b1e72a301293cd`.

## Reproduced defect and minimal correction

FireController previously supplied configured `muzzle_offset_{x,y,z}` only to
the degraded center-intercept and measured-ray calls. Ordinary plate tracking,
pre-aim, and center hold initialized a zero-offset TrajectorySolution. Thus a
single configured barrel silently had different origins in different branches.
The correction supplies the already-supported optional extrinsic to that
ordinary trajectory instance. It adds no calibration value or parameter.

A stationary legal four-plate target, center `(2.5, 0, -0.3)` m, front radius
0.31 m, bullet speed 22.5 m/s, and explicit test muzzle `(0.27, 0.085, 0.04)` m
reproduces the defect without a detector or simulator. The old aligned command
permits fire, but an independently integrated physical projectile crosses the
front plane 85.000 mm laterally and 51.620 mm vertically from its aim point.
The patched residual is 0.0261 mm. For the separate `(0.38, 0, 0)` test fixture,
vertical error decreases from 15.329 mm to 0.757 mm. These values are tests,
not defaults for hardware and not a measured match improvement.

The retained oracle independently implements the documented 5 ms semi-implicit
gravity/drag integration and muzzle rotation; it does not call the production
plane intersection for its acceptance calculation. Twenty-seven ordinary cases
and 24 pre-aim/center-hold cases span three ranges, both sides of zero height,
and forward/lateral/vertical muzzle translations. The fixed residual bound is
1.1 mm, consistent with the existing point solver's 1 mm convergence threshold.
The old code exceeds 110 mm in each group. Center hold still never permits fire.

## Reachable close-range solver failure

Using the correct muzzle in every branch exposes a pre-existing numerical
failure: target `(0.89, 0, 0)` m, muzzle `(0.38, 0, 0)` m and 22.5 m/s is reachable,
but the old rotated-origin fixed point exhausts 32 steps. Its final pitch change
is about 1.189e-6 rad, above its unchanged 1e-7 rad threshold. It returns no aim.

Only after that loop exhausts, the correction obtains yaw geometrically. For
horizontal target range D, barrel-local target lateral coordinate must be the
fixed muzzle lateral translation m_y, hence:

    yaw = atan2(target.y, target.x) - asin(m_y / D)

It rejects D <= abs(m_y), then invokes the existing fixed-yaw, low-arc pitch
solver with its original forward-integrator residual and symmetric-slope
checks. This changes neither successful legacy solutions nor the zero-extrinsic
path. Three rotated copies of the reachable case independently verify position
and flight-time residuals. No iteration limit, acceptance tolerance, attack
window, measured-ray gate, or observation gate is loosened.

## Reproduction

The normal standalone CMake entry registers these three regressions:

- `muzzle_branch_geometry`
- `muzzle_nontracking_branches`
- `muzzle_solver_convergence`

For genuine before/after evidence, build the same regression sources against
the separately frozen baseline tree; `--before` checks the expected old defect.
The new candidate-only CTest registrations do not pretend to build that baseline.
`zero_muzzle_branch_equivalence_test.cpp` is an output-only, hexadecimal-float
comparison driver; its separate baseline/candidate outputs must be compared.
It is not registered as a candidate-only equivalence assertion.

## Scope and remaining limits

This patch uses only tracked target estimates and known own-gun calibration.
There is no enemy-truth input, fixture edit, parameter fitting, benchmark scoring
change, or robot deployment. The existing center interceptor still approximates
armor as vertical radial planes; Trackable provides centers rather than full
oriented plate poses. A 15-degree physical plate is not exactly that plane.
The finite standalone suites do not establish full 15-degree collision fidelity,
real-time muzzle pose during trigger delay, own-motion velocity compensation,
actual hardware calibration, 1 kHz timing, or closed-loop match performance.
