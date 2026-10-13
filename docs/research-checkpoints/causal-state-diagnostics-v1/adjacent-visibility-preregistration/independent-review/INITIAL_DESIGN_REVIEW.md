# Initial prospective design review

The bounded adjacent-board experiment is plausible as a falsification study, but implementation is not yet qualified. The proposal preserves T2, uses sensor-only inputs, maintains the originally accepted observation mask and atomic correction transaction, and leaves physical phase qualification unavailable.

Before source freeze, clarify exact cost formulas and unchanged helper provenance. The fit is the sum of final accepted lightbar coordinate residual squares divided by the original observation variance. The motion score uses the full unchanged predicted-prior 11x11 covariance through the same LLT solve, with only angular difference wrapped; no independent weighting or replacement P.

The old T2 winner must be computed first. All original partial trials and newly eligible adjacent trials must participate in the same unique Pareto semantics. No new unique eligible winner means exact old T2 winner, not slot-zero original association. The historical preserve-original macro that commits trial0 would be the wrong isolation reference when T2 chooses a partial trial.

Full posterior visibility must be evaluated on the actual corrected transaction, not a manually rotated/relabelled state. No theta increments, radius/height permutations or alternate covariance may be injected to satisfy visibility. Mirror, reversed-corner, opposite-board, large-angle and symmetric-tie fixtures must be specified prospectively. An admitted invalid fixture rejects the rule; do not tune a new angular threshold after seeing failure.

The frozen development evidence independently confirms the preceding 2.31s T2 correction is consistent and the 2.34s correction is not. This establishes entry eligibility for the demonstrated example; it does not establish that a new hypothesis passes consistency, visibility, covariance or Pareto checks. Current wrong-prior/reversal risk remains and all four historical T1 reversal counterexamples must cover onset, not a selected late frame.
