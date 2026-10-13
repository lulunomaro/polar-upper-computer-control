# Failed causal angular-forecast study v1

Status: UNSUPPORTED_FULL_SCOPE. No controller, EKF, native actor or hardware integration.

The first preregistered192 synthetic holdout cells finished:69 improved phase RMSE,99 worsened; all48 noisy-constant cells and23/24 abrupt-reversal cells worsened. The fixed comparison of four previously issued forecasts did not prevent overfitting/lag at transitions. These negative results do not qualify a dynamic predictor. The two seeds196613/262147 are now consumed and cannot be reused as unseen data for later tuning.

The16 initial mechanical tests passed, but independent source review identified gaps those tests missed:
- push processes lifecycle tokens before rejecting globally late timestamps, so a stale different token can clear current history. This violates the intended late-data contract.
- Proposed phase/derivative outputs need additional finite/overflow domain checks.
- Exact integer-horizon matching on the fixed0.1/0.2s test does not establish availability under continuously varying real ballistic horizons.
- Required genuine generation/basis/topology metadata is absent from the current Trackable API. Explicit synthetic tokens do not supply real integration evidence.

The source, seal, tests and first results remain unchanged. These issues have NOT been silently repaired in this version. Development was paused to inspect a newly supplied actual NUC archive and source/configuration differences. No scenario-specific switch or ground-truth online input was introduced.

The initial draft is separately retained. Before behavior evaluation, independent review required forecasts to be stored when originally issued rather than recomputing past origins; that change is recorded in CONTRACT.md. All accuracy results refer to the sealed corrected-bookkeeping version, which still fails as above.

Run mechanical tests with `python -m unittest discover -s tests -v` from this directory. The scorer uses standard Python only. To rerun accuracy without overwriting the evidence, copy this directory to a new location, move its original HOLDOUT_RESULTS.json and REVERSAL_TRANSIENTS.json into a separate retained-results subdirectory, then run `python evaluate_holdout.py`. It verifies the original PREEVALUATION_SEAL first and refuses to overwrite existing result files. Timing values are shared-host Python measurements, not native real-time qualification.

## Archive verification limitation

Run without `-O`, `-OO`, or `PYTHONOPTIMIZE`. The sealed historical evaluator uses Python assertions for source-seal verification; optimized Python would remove those checks. This version is preserved unchanged and remains unqualified. The publication copy adds only this README warning; CHECKPOINT_FILES.json maps the original and published hashes.
