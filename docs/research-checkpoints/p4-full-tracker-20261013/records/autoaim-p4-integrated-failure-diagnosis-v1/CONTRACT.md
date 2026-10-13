# Read-only integrated P4 failure diagnosis, all eleven registered streams

This follows rejected RC freeze d012697ce2e579904af15468bdba7a8d532fc165a0067aba73867764572058d2.
No source/control edit, actor/NN/GL replay, threshold scan, or new candidate. Use all
11 streams in original order, every900 positive exposure/2501controls. Missing
alignment is reported, never replaced by GT or a better-matching observation.

Questions and falsifiable checks, fixed before the following stratified calculation:
1. Is init-default configuration a differential numerical path for these inputs?
   Inspect original PoseEstimator flags and default init flags in source. For every
   original and proposed normal-board object, compare cached success/pose to the
   same-exposure PoseEstimator result by exact source_index, genre/color, and IEEE
   p/q. Input_id differs by documented roles (PoseEstimator original index, raw init
   -1); never change stored values. Report actual genres and every mismatch. If all
   applicable p/q agree and fixed_normal_pitch matches, a normal-pitch default flag
   discrepancy is ruled out for this archive. This does not rule out effects of
   different initialization geometry from the corrected measurements.
2. Are omega-error/correction changes concentrated at switching original/refined
   measurements? Partition every exposure by previous→current actual whole-frame
   selection: O→O,O→P,P→O,P→P plus explicit first exposure. Separately cross with
   whether an authoritative accepted init/reinit is committed at that exposure.
   Count all exposures, matched corrected states, unmatched states, absolute omega
   error and squared-error delta RC−R0, and correction delta omega from the recorded
   predicted prior to selected posterior. GT supplies only offline omega error at
   the exact exposure; no trajectory/association truth is fed to any algorithm.
   Report per-stream and pooled counts, never only06 or only failures. Transition
   strata are descriptive, not randomized causal evidence.
3. Quantify actual pixel intervention: within each frame's exact original/proposed
   source_index and unchanged metadata, report corner displacement RMS (pixels),
   relative two-lightbar height change, actual selection/mask and rejection reason.
   Adjacent frames' aggregate intervention magnitudes may be compared but are not
   treated as the same physical board. No temporal nearest-GT matching or relabeling.
4. Enumerate every actual init-cache use and branch ranking from existing records,
   separating speculative calls from authoritative initialization/committed basis
   changes. List whether selected changed objects used a non-legacy PnP branch.
   Do not attribute a continuous tracking correction directly to init when no init
   call occurred. Report accepted-bar/association-label and consistency changes as
   model-internal metadata, without claiming physical board identity.
5. For every registered worse recovery interval in all streams, preserve its whole
   reversal-to-next-reversal interval and exact first-correct times; summarize
   actual selection transitions, initialized identities, corrections and errors.
   For all full4 gaps, report current tracking/finite direction separately. Gaps
   in the four-point output cannot be relabeled loss of tracking.

Interpretation: a matched flags/pose identity check can exclude that specific
implementation-path mismatch. Correlations between switching and omega error may
support or falsify a proposed mechanism but cannot establish a remedy. Continuous
state histories already differ, so a real ablation would require a separately
approved, pre-registered numerical candidate; none is authorized here. If logs lack
per-update innovation/K, state that limitation rather than inventing a gain cause.
