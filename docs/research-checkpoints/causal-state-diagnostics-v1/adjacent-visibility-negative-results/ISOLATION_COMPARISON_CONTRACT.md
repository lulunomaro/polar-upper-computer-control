# Pre-run isolation comparison amendment

The independently approved third TU is a log-only copy of original T2, built with
exactly the same O2 flags and remaining object identities. It emits complete
post-commit numerical state, P, Q, R, counters, initialization timestamp, readiness
consistency, camera, geometry cache and Addition fields. Compare ALL these fields
bit-for-bit (parsed IEEE-754 binary64 and original raw spellings retained), with
no tolerances. selected_trial versus committed is an additional internal atomicity
check, not a substitute for independent baseline equality.

Full diagnostic T2 must match the frozen original T2's 21 native response fields
and its original causal events exactly. Additional full_model_state and old
transaction_decision logs do not alter the native response. Native identity fields
are included, never silently omitted.

Isolation does execute real speculative extra trials. It must preserve truthful
trial count and log all such trials. Thus its original causal records can differ
ONLY in candidate_count for model_correction_trial/model_correction_commit, and
can contain the genuinely extra speculative trial/association events. These are
predeclared diagnostics, not control-field exclusions. For corresponding original
trials, all other fields must equal the independent T2 records exactly. Commit and
prediction theta/omega, instance/basis, commits/update_count, accepted, reason,
selected, consistency and identity-valid must be identical. Only the candidate
count is removed from causal comparison. If there are extra model_initialization
or model_prediction events, any unknown diagnostic/control difference, missing
commits or full-state difference, stop; do not widen the exclusion.

When pairing speculative original trials, use the transaction's original T2 pool
size and ordinal; new trial ordinals >= that pool are the only additional trial
records allowed. Additional adjacent_recovery events record actual eligible,
t2_count, t2_chosen, trial_count, suggested and committed choice.

The candidate/source and log-only baseline diff is preserved in CANDIDATE.patch;
BASELINE_LOG_ONLY.patch is the diagnostic-only addition to original causal T2.
No falsely labelled two-TU claim: there are three RobotModel compilations.
