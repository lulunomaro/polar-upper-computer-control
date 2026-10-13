# H1 horizontal-radius initialization: mechanism confirmed, promotion rejected

A real RobotModel initialization inconsistency was reproduced and corrected in an
isolated C++ candidate. The complete fixed CPU comparison does **not** pass the
prospective per-stream non-regression gate. Do not replace T2/production or report
closed-loop/hit improvement.

## Actual implementation and strongest mechanistic evidence

The old code subtracts a nominal15degree pitch from a noisy PnP pose and uses the
remaining3D direction as a .2m horizontal radius. When actual PnP pitch differs,
this injects a vertical offset and shortens the horizontal radius, inconsistent
with the same model's forward geometry. H1 preserves its old yaw and all T2
filter/association/fire behavior; it projects that radius direction to a horizontal
unit vector before forming the initial center. Numerically degenerate/nonfinite
proposals preserve the old complete initialization result.

The exact archived8.53s current Armor2d/camera was re-solved with the original
C++ RobustPnpSolution, not assumed equal to its separate outer DTO. Both position
and quaternion match the stored PnP exactly. The old actual center/yaw exactly
reproduce the recorded reset. Nearest modeled board-center error relative to that
PnP translation is68.48mm originally and2.78e-17m with H1. Four-corner vector RMS
falls37.5931→1.75083px. This establishes model consistency, not that PnP equals
physical truth or that the earlier association/reset cause was fixed.

2293 helper checks pass ASan/UBSan. Actual archive genre4 is verified by the separate
REV02 micro-fixture; the original same-small-geometry named-enum8 fixture remains.
All first gate failures and corrections are preserved. See MECHANISM_NOTE.md.

## All seven fixed observation streams, paired original T2 future times

| Archived stream | Paired rows | T2 four-board RMS error m | H1 m |
|---|---:|---:|---:|
| reversal development03 |2254|.371485197|.371389701|
| constant old |2398|.230956245|.229953539|
| constant combined |2293|.203392687|.198096149|
| non-reversing old |2345|.265091860|.264403941|
| non-reversing combined |2314|.262394915|.262036390|
| alternating heights old |2367|.224341454|.225814242|
| alternating heights combined |2320|.199890373|.193929868|

Six improve, one regresses1.473mm. The reversal change is only.096mm, not a large
accuracy gain. Complete denominators, all455 original shot times, actual controller
four-point counts and tracking intent are retained. All7 full geometry reconstructions
match original model/iteration output within8.89e-16m. The metric compares all4
boards with24one-to-one permutations, preserving tie/temporal/locked-segment results;
it does not certify permanent physical board identity.

All seven native/isolation streams have2501responses×21fields. Isolation matches
original T2 responses byte-for-byte and all original JSON events/full state/P/cache
exactly after removing only the new init_geometry diagnostic. Native actual candidate
runs do no inference. Candidate and T2 have the same successful initialization and
internal-reset counts on these7streams; the non-reversing old stream retains one
internal reset in each. All other7-stream initializations are one per stream.

The failed height-old stream is dominated by centroid world-x error, not alternating
height: its mean squared x contribution increases .000668407m² while total increases
.000662984m²; the alternating-height increment is only4.16e-8m². This is explanatory
algebra, not a causal proof that calibration, detection or a particular update is wrong.
The non-reversing combined omega RMSE also increases .740409→.740561rad/s. Small
omega-tail and signed-bias regressions remain in FULL_COMPARISON, not hidden by RMSE.

## Existing fixture outcomes and retained failures

- All18 synthetic motion/noise/distortion cases6498frames executed. No new
  post-reversal correct-sign delay in any of12nonzero-speed combinations.
- Original motion accuracy assertions remain1406failures. Original mature-output
  false checks increase2→4. These are not qualified precision tests.
- The two additional unavailable frames are scenario2/5, negative initial4pi,
  frame319, with6px noise. Both cross the unchanged final-posterior bound13.276704:
  max normalized residual13.273561→13.282205 and13.268943→13.277639. Both retain
  count319, finite lowPxy and recover readiness next frame. No gate was relaxed.
- Original90lifecycle checks pass. Original17recorded check process fails because
  it requires reproducing a historical wrong-direction omega<-10 at.4125s; H1 is
  +12.2156 at that frame. It must NOT be reported as17/17passed.
- The original recorded harness has two identical model clones. Each has one internal reset: T2 at.45s and H1 at.17s. The reset is earlier,
  not an extra reset in total. This is one scenario's repeated event, not two
  independent experiments; explicit end-of-test reinitialization is separate.
- Root-approved separate recorded_supplement.cpp changes exactly that one historic
  bad-trajectory prerequisite into logging. All remaining16 safety/recovery/stray-bar/
  empty-observation/reinit checks pass baseline, isolation and candidate. Original
  source/failed output remain untouched. Supplement does not erase the17-check result.

## Reproducibility and scope

CONTRACT/PROPOSAL preceded code and output. PREBUILD and BUILD_MANIFEST_REV02 bind
only two rebuilt RobotModel translation units plus the helper/microfixture. Other
native and fixture objects are exact reused T2-era objects, not a full clean rebuild.
EVALUATION_PRE_RUN_SEAL binds6468source/input/PNG/config/evaluator identities before
behavior replay; FOCUS_IDENTITY_AMENDMENT binds the corrected exact-category fixture.
All external PNG hashes were checked; none was re-rendered or inferred.

Portable helper test requires C++23 and Eigen headers (adjust the explicit include
root): g++ -std=c++23 -O1 -fsanitize=address,undefined -Isource -I<EIGEN_PARENT>
test_horizontal.cpp -o helper; ASAN_OPTIONS=detect_leaks=0 ./helper.

Full original build/replay needs the exact archived dependency/object/input layout
recorded in the private manifests, original seven JSONL streams/configs and existing
runtime libraries. Those external binaries/assets are not supplied by a source-only
research checkpoint. Historical commands contain author-machine paths; a redacted
publication view is evidence, not a claim that path placeholders auto-expand or a
fresh clone runs the complete replay. Use a new output directory: scripts exclusively
create results and must not overwrite this checkpoint.

Qualification boundary: CPU/fixed-observation research only. Baseline T2 differs
from production079a and original NJUST; this comparison establishes neither full
system superiority nor live-hit improvement. No real hardware output, new closed-loop,
production replacement, threshold search or reclassification of failed neighbors.
