# One fixed angular-process-noise hypothesis

Frozen before this candidate's outputs on either development or regression inputs.
This is a falsifiable research candidate, not a established implementation bug or
an inferred physical calibration. No parameter scan or rescue retuning is allowed
in this stage. Failed results remain in the report.

## Mechanism, units, constants

Keep the 11-state model and its original mean F, angle wrap, observation H/R,
association, reset, geometric limits, hysteresis and firing policy unchanged.
Change only the angular 2x2 process covariance added in RobotModel::predict(dt).
Other nine process-noise state entries remain the inherited discrete values.
This is deliberately a narrow mixed model, not a full continuous-noise rewrite.

Consider independent Wiener processes with continuous model
  d theta = omega dt + sqrt(q_theta) d B_theta
  d omega = sqrt(q_omega) d B_omega.
State units are theta rad, omega rad/s; q_theta is rad^2/s and q_omega rad^2/s^3.
The original mean is still constant angular velocity. The covariance allows
unmodelled rate variation; it neither estimates acceleration nor forecasts a
known upcoming reversal. The two independent sources give exactly
  Qaa(dt) = q_theta dt + q_omega dt^3/3,
  Qaw(dt) = Qwa(dt) = q_omega dt^2/2,
  Qww(dt) = q_omega dt.
Derivation: integrate exp(A tau) diag(q_theta,q_omega) exp(A tau)^T from0 to dt,
where A=[[0,1],[0,0]]. For nonnegative spectral densities and dt>=0 the covariance
is symmetric PSD and has the semigroup property with the unchanged CV F.

Engineering reference period h=.025 seconds (40Hz) comes from the earlier project
context supplied by the parent: NUC about40fps versus simulation about36fps.
This is a new explicit anchoring assumption, NOT evidence the old Q was calibrated
at40Hz, and NOT selected by trying case03 outcomes. Actual model intervals were
.025 to .1875s; that diagnostic observation does not establish the reference.
Preserve the frozen old diagonal variances at that engineering period:
  old Qaa = .0001 rad^2, old Qww = .2 rad^2/s^2,
  q_omega=.2/.025=8 rad^2/s^3,
  q_theta=(.0001-.2*.025^2/3)/.025=.002333333333333333 rad^2/s.
Both are nonnegative. At h the two diagonal entries are preserved and Qaw=.0025
rad^2/s is newly nonzero. It is impossible to keep the old zero cross term with
this continuous rate-noise model, and that change is intentional and declared.
At dt=0 the angular Q is zero; negative/nonfinite dt is outside this prototype's
caller contract. The frozen config must match the two original diagonal values;
runner preflight rejects a different config. No claim of general-config readiness.

Hypothesis: time-integrated uncertainty/cross-covariance may let geometrically
supported innovations correct angular rate faster after longer observation gaps.
Counterhypothesis: the weak/ambiguous measurement and future-CV limitation dominate,
so this small model-consistency change may do nothing or worsen phase/noise.
The existing 25ms versus longer-gap results do NOT already support Q as main cause.

## Exact three-way comparison

T2: original unchanged T2 RobotModel, original T2 fire/trajectory objects.
T3B: same original T2 RobotModel, original T3B fire/trajectory objects.
Candidate: T2 plus ONLY the above angular Q change. Candidate versus T2 isolates
this model change. T3B is a reference comparator, not silently mixed into candidate.
All use the same numeric wrapper, detector-replay whitelist, own pose, original
clock, calibration/config and already-built other objects. Default-off causal
logging is enabled on all model objects solely for evaluation. The separately
qualified .eval covariance repair is NOT mixed into any branch in this comparison.
No control input includes GT, scenario names, future frames or shot outcomes.

Development stream: actual T3B case03 newly qualified measured900frames/2501requests.
Regression controls: all six old/combined01constant,02nonreversing,04alternating-height
streams in autoaim-round2-independent-controls-v1/SOURCE_FREEZE.json
SHA5e5366fd3901b7e08351992b130dbc987f380948bfa3722beb3ea2aaebca0526.
They are previously observed project data, held away from this round's tuning only.
Neither old nor combined trajectories are passed off as original T2 trajectories.
Case05/06 are not needed to select this candidate; true whole-target-vertical
closed-loop retention remains a later gate, not covered by alternating plate heights.

## Pre-run gates and bounded qualification

1. Pure mathematical/helper unit tests: finite nonnegative PSD at dt0,1e-9,.001,
   .0125,.025,1/36,.05,.1,.1875,1 seconds; exact symmetry, limiting zero, reference
   diagonals, positive cross covariance, dimensional formulas, monotonic variances,
   CV semigroup composition on fixed (.0125,.0125),(.025,.05),(.001,.1875) pairs.
   These are property test inputs, NOT a performance threshold search.
2. Reuse the full existing90 RobotModel lifecycle fixture; any failed baseline
   contract stops candidate performance interpretation. One candidate model TU,
   reused all other native objects; helper-only microtest compile is separately logged.
3. Seal all source/config/object/binary/stream identities before candidate replay.
   Reproduce T3B numeric outputs on development exactly against all21 known fields,
   with its already-declared numeric-vs-image protocol differences accounted for.
4. All2501 requests per variant/stream remain. Record21field differences including
   IEEE low bits, every tracking/reinitialization/association/firing transition and
   missing model result. Zero detector inference. No renderer or physical simulation.
5. Offline evaluate target angular-rate and model phase at every available committed
   exposure, forecast phase at each ORIGINAL T2 baseline forecast horizon, and native
   aim direction differences. GT is evaluation-only. Missing/extra valid timestamps
   are reported separately, not removed to improve a metric. All baseline frames,
   all original requests and all original emitted-shot times remain denominators.
6. To warrant requesting a new closed-loop test, candidate must reduce development
   all-common-exposure omega RMSE and all-baseline-horizon phase RMSE relative to T2,
   with no decrease in valid tracked outputs. Each of the six regression streams must
   have no increase in either of those RMSEs beyond1e-9 rad(/s) numerical comparison
   tolerance, no added tracking losses/reinitializations, and no lost baseline-valid
   evaluator rows. Report maxima/p95/full per-time errors even if mean gate passes.
   This intentionally strict gate may reject a useful tradeoff; do not relax after
   seeing results. Unavailable valid truth/model phase is a blocker, not a pass.
7. Report should_shoot true->false and false->true for ALL requests. Improvement that
   depends on a reduced fire denominator is not accepted; geometric forecast metrics
   are computed independently of candidate fire permission. These bits are intents,
   not emitted bullets or hit rate. No stopping fire or changing hit boxes/rules.
8. No claimed closed-loop/hardware/LAN/performance qualification. If gate fails,
   preserve the negative result and keep original T2. Do not scan q/reference period.
