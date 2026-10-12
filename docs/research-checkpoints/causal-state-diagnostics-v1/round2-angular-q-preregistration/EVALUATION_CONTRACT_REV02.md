# Evaluation definitions sealed before any candidate trajectory replay

This supplement narrows the preregistration; no output-driven metric choice.
Units: seconds, metres, radians, rad/s. All analytical target truth is accessed
only by the evaluator after actor responses are saved. The actor receives only
previously frozen sensor measurements, own pose and control clock.

## Rate metric

Each committed four-plate RobotModel update is joined to its tracker_frame
exposure_ns, never control_ns. Rate error is model omega_after minus analytical
omega at that integer exposure time. Compare common exposure timestamps between
T2 and candidate and separately enumerate missing/extra/mismatched model rows.
A dropped baseline row blocks the gate. Include initialization rate0 as a separate
all-exposure metric; the primary committed-update metric retains every original
T2 committed exposure. No shoot-true conditioning. T3B is reported separately.

## Stable phase gauge, not per-frame relabeling

The diagnostic fixed-gauge phase metric is explicitly NOT a proof of physical
plate identity. For each genuinely new T2 (instance_epoch,basis_epoch), use only its
first accepted model_initialization and that frame's exposure time. Choose k from
{0,1,2,3} minimizing abs(remainder(theta_after - theta_GT - k*pi/2,2*pi)); exact
ties choose the lower k. Record every candidate distance and the selected k.
Freeze this k for the entire T2 generation. Candidate and T3B never select their
own k from truth. Map a variant generation to T2 only when its accepted
initialization has the same control timestamp, frame exposure timestamp, genre,
and bitwise theta_after/omega_after as that T2 initialization. Reuse T2's k for
that entire mapped generation. Any extra reset, different initial identity/state,
or generation that cannot be mapped is unavailable and blocks coverage. Do not
re-align a variant with GT after an extra reset or use a later favorable sample. Do not fit a continuous phase offset;
initial measurement error remains. Do not change k on an association commit,
future error, plate visibility or a score. Phase error subsequently uses the full
2*pi remainder of model theta minus (theta_GT+k*pi/2). All basis changes/missing
initialization are disclosed, no retroactive use of a later better alignment.

The alternating-height case04 does not carry physical plate labels through this
native model trace. The first model uses generic radii/heights and the camera can
show symmetric/equivalent plates. A nearest orientation gauge alone cannot certify
front/back or high/low physical identity. Thus absolute PHYSICAL-PLATE phase
qualification is unavailable on these records and is a hard blocker to claiming
the original absolute-phase promotion gate passed. Fixed-gauge numbers may expose
regressions but may not silently substitute for that gate. No frame-wise nearest
GT plate match or modulo-pi/2 folding is allowed. The same limitation is disclosed
for any other trace whose physical plate identity cannot be established.

Also report gauge-free forecast rotation-increment error:
  (omega_model * H) - (theta_GT(t_future)-theta_GT(t_model)).
This is unwrapped radians (also provide a2*pi-wrapped descriptive error separately).
It isolates rate/constant-velocity extrapolation but deliberately excludes initial
phase error; it cannot substitute for the unavailable physical absolute-phase gate.

## Fixed T2 comparison horizon and sampling

Use each original T2 fire_horizon record with four input points and a nonempty
iterations list. Baseline model time t0 is that record's model_ns. The common
horizon is H=increment+iterations[-1].time_in. Source clone->jump_into(new_time+
increment) uses time_in for the actual last ordinary geometric prediction. Do not
replace it by the resulting ballistic time_out or a candidate's more favorable H.
Verify increment == (control_ns-model_ns)/1e9 + original config shoot_delay (0.04s).
The fixed target time is integer t_future=t0+round(H*1e9).

For each variant at the same control_ns, take its current model input phase/rate
and model timestamp tv. Its prediction is phase(tv)+omega(tv)*(t_future-tv)/1e9.
Compare to analytical truth at exactly t_future under the inherited mapped T2 fixed gauge.
Missing/not-four-point/nonfinite/unqualified-identity variants stay as unavailable
rows and block coverage, not dropped silently. Candidate shoot bit has no role.
Compute standalone per-exposure fixed-gauge phase as well as forecast errors.

T2 center-intercept branches may overwrite the ordinary iteration attack point
without logging the replacement time. For those rows the ordinary-iteration H is
only a fixed exogenous diagnostic horizon, NOT the final center-intercept command
or actual bullet arrival. Mark intercept_used and report separately. They cannot
establish final aim/hit correctness. The same applies to non-four-point fallback.
Every original emitted-shot control time is joined and reported even if its phase
metric is unavailable. Shot times are evaluator-only, never actor input.

## Decision

The original unit/lifecycle/tracking/full-output gates remain. Any failed numerical
or coverage criterion is a negative result. Even favorable rate/fixed-gauge numbers
cannot request closed-loop promotion while physical-phase identity remains blocked.
No new threshold, wrap convention, gauge or parameter may be chosen after results.
