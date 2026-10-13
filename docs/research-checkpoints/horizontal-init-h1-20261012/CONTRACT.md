# H1: horizontal-radius-consistent RobotModel initialization

Prospective bounded research, 2026-10-12. Baseline is the frozen T2 tracker, not
production 079a and not original NJUST. No failed observation-conditioned neighbor
rule, continuous-Q rule or T3B fire rule is enabled. Only RoboMaster nonlethal
simulation and offline fixed-observation CPU tests are in scope.

## Mechanism and coordinate contract

RobotSolution represents four board centers by a center plus horizontal forward or
lateral radii; board 0 and 2 have the center's z, and board 1 and 3 add hl. At init
rf=rl=.2m, hl=0 and yaw is inferred from the chosen widest current Armor2d through
RobustPnpSolution. The returned PnP translation is the selected board center in odom.
The source removes a nominal +15 degree pitch from the actual PnP orientation, then
adds .2 times that 3D direction to the translation. Actual PnP pitch is not forced
to15 degrees. Thus the result is generally neither horizontal nor a horizontal
radius of .2m, although the initialized forward model immediately assumes both.

At the archived failed neighbor candidate's8.53s internal reset, recorded PnP z is
-.3249035529074058m while the reconstructed model z is-.3923715376045652m. This is
an observed consistency counterexample, NOT evidence that changing initialization
prevents the earlier association error or the reset trigger. Its raw detector/PnP
and camera input is kept as a mechanistic fixture only. The new performance baseline
remains T2. No GT or future sample enters initialization.

The model's fixed15 degree inclination is an existing approximation, not a claim
that all real boards or their noisy PnP estimates have that inclination. An
initial board-to-center horizontal offset is the representable constraint being
repaired, not a newly inferred physical vehicle center. Unknown radius and
alternating-height ambiguity remain unchanged at .2/.2/0.

## Exact candidate behavior

Compute the old nominal-pitch-removed direction and old yaw exactly as T2. Retain
the complete old center as fallback. Normalize only the direction's x/y components
and set its z component to zero; new center = PnP translation + .2*horizontal_unit.
Using the old direction preserves the original yaw convention and does not add a
second pose solver, angle search, index relabeling or visibility policy. For the
actual RobustPnpSolution zero-roll output, this is also the horizontal projection
of its armor inward normal, up to floating-point roundoff.

Helper rejects nonfinite translation/direction/radius, nonpositive radius, and a
numerically unresolved horizontal direction: hypot(x,y) must exceed
32*epsilon_double*hypot(x,y,z). This bound handles loss of horizontal sign at the
vertical singularity, not sensor uncertainty. Use stable hypot and check finite
result. Rejection retains the complete old initialization result, including old
center/yaw. No new rejection of observations, no suppressing correction/reset.
The normal PnP accepted pitch interval is far from this arithmetic singularity.

Keep widest-armor selection, PnP, old yaw/optional pi visibility choice, original
state limits, zero initial velocities, P, Q/R, update count, timestamps, basis and
instance semantics. All later T2 association, prediction, posterior guard, output
and firing rules remain untouched. A preserve-original build calculates the new
helper but commits the old center. New trace is stderr-only and records already
computed PnP/direction/old/new/chosen centers; it never runs a second solver.

## Mechanical tests before performance evaluation

- Grid over yaw, negative/positive pitch (including actual accepted range), roll,
  positive/negative/zero positions: selected modeled board center coincides with
  PnP translation, horizontal norm equals .2, z is unchanged, old yaw retained.
- At nominal +15 degree pitch and zero roll, new and old geometry agree within
  double arithmetic tolerance. This is not a bitwise-equal trajectory promise.
- Direct vertical, nearly vertical, zero normal, NaN/Inf, overflowed center,
  nonpositive/invalid radius return no proposal; old fallback unchanged.
- Translation/rotation equivariance, alternative quarter-turn/half-turn labels
  retain the full geometry set; no GT-optimal per-frame board selection.
- Compile ASan/UBSan helper unit and test the actual archived8.53s input with source
  PnP and model code, verify actual solve equals recorded PnP before interpretation.
- Existing18 motion cases,17 recorded and90 lifecycle assertions retain original
  pass/failure records; check reset and legal reversal transient coverage.

## Fixed CPU replay and evaluation, no new rendering/inference

Seven exact streams in autoaim-angular-continuous-q-candidate-v1/INPUTS.json;
original T2 full-state baseline from autoaim-adjacent-visibility-recovery-v1
(development03) and autoaim-observation-conditioned-numeric-v1 (other6).
First all7 isolation streams must match all21 native response fields byte-for-byte,
all original events after removing ONLY the new init-geometry event, and full
committed state/P/cache/additions. Stop attribution on any unknown mismatch.
Freeze source/helper/tests/build commands/linked objects/config/binaries/inputs and
evaluation script before candidate performance output. No changing rules after
scores, no treating this already-seen data as independent holdout.

Keep every original T2 exposure and fixed forecast time, including candidate
fallback/reset intervals. Reuse the independently reviewed all4-board24-bijection
geometry metric; never choose one GT-optimal board as a phase score. Preserve
set/locked-segment ambiguity and every reset; new reset cannot earn a GT relabel
that replaces original phase identity. GT is loaded only by the separate analyzer.
Report all7 rows, exposure and paired forecast3D center/z/xy/radius/alternating
height/normal and angular-speed errors, all initialization/internal reset events,
full vs fallback output and original shot-time coverage. Report pre/post8.53s
paired strata and every new initialization transition (same time windows in both).
Keep mean signed bias and maxima, not just aggregate RMSE. Source forward-model
reconstruction must agree <=1e-9m before geometry scores are interpreted.

A forward-geometry correction alone is not performance qualification. Initial
bounded promotion requires no lost original comparison coverage, no additional
actual successful reinitializations, no worse per-stream four-center forecast
RMSE (>1e-9m arithmetic tolerance), and a strict reduction somewhere. Report omega
and other metric regressions separately even if this primary gate passes. Any
failure freezes the candidate and its limits, then motivates a separately
registered follow-on only with additional causal evidence. No automatic closed-loop
or production authorization follows from these tests.
