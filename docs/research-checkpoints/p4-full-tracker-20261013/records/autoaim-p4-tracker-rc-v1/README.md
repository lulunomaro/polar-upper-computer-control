# Integrated P4 candidate: rejected at the fixed old-data gate

The candidate finished all eleven pre-registered streams. Five pass all registered
conditions; six fail at least one. No new image/NN/GL or closed-loop test is allowed
from this result. Existing T2 remains the retained baseline.

All eleven current-exposure full-four-board geometry RMS values improve. Ten fixed
T2-horizon values improve; 06 combined-source worsens from 0.5406723876 to
0.5505721210 m. These geometry improvements do not cancel angular-rate, recovery
or coverage failures. SUMMARY.json retains every stream and failure; full values,
row denominators and gzip row data are in EVALUATION_RESULT.json and results/.

Development03 improves exposure geometry 0.2902724551 → 0.1700672715 m and omega
RMSE 3.5805193304 → 3.3858800977 rad/s, but one registered reversal recovery changes
0.110456762 → 0.410456762 s. It also loses full-four-point prediction output at
17 control timestamps. No baseline tracking=true timestamp is lost in any stream.
The full4 gaps must not be called actual loss of tracking. Other full4 gaps occur
in 02 old (3), 06 old (16), and 06 combined (125). All such timestamps are saved.
The two 06 recovery failures add respectively 25 ms and 137.5 ms. Original
initial-instance counts do not increase; 06 combined has fewer committed internal
resets (2 → 1), while the other counts are equal. Counts alone do not establish
causes or timing equivalence.

## Implementation and safety qualification

This independent wrapper uses the previously frozen original T2 RobotModel, P4 PnP
and immutable per-input init tables. Call-specific default flags remain bound.
Unchanged observations/results are strict IEEE identity; incomplete acceptance or
invalid tables selects the entire original current-frame path. Neither original
3D from archive nor a partially mutated tracker is used to rescue a failed candidate.
Stored 3D is only an original-current-PnP identity oracle.

The new production main repeats all eleven RI streams before any RC execution:
27,511 complete 21-field controls plus every old/new deterministic state and full
Robot P are exact against the signed R0. Independent review additionally verifies
89 actual cache hits and no direct fallback. Independent RI signoff is
INDEPENDENT_NEW_RI_PASS.json, bound to PRE_RUN_SEAL 69099e982976d617ec5dd4b59fd10e2b6d166899b41cbf9dab4c4363b09175ff.

Four fixed fault-only tests pass. Both proposed-table and original-table faults
produce 110 original controls and all original deterministic state exactly, selecting
original cache and original direct respectively. Actual selected proposed-cache
late feature/key faults emit an error on request four, exit 2, and never publish
that request's normal control or fire result. Helper40 ASan/UBSan and evaluator19
pure checks pass. These are CPU boundary qualifications, not performance benefits.

Robot private-state/P, cache and lifecycle qualifications inherited from the prior
signed stage remain explicitly Robot-only. Other models were not given newly
invented private-P qualification. The original 90/17 fixture passes and18motion's
1406 historical accuracy failures remain as recorded in that stage.

## Inputs, provenance and reproduction

All eleven streams were already seen. Each has2501controls,901 scheduled frames
including explicit empty t0, and900 accepted positive-exposure frames. Original
pixels are read for P1, but detector inference is zero. Existing own pose and clock
remain unchanged. GT is used only by the frozen evaluator after execution.
R0/RC numerical responses are not physical shots or hit outcomes.

PRE_RUN_SEAL binds10,383 original inputs, source, model/config/object dependencies,
binaries and evaluators. BUILD manifests retain exact commands/hashes and failed or
superseded build versions. Executable entrypoints reject -O/-OO before output.
Each run requires a new output directory and >=1GiB disk. Raw observations and
baseline archives are external local dependencies, not an independently standalone
clone or public-material bundle. No Git publication occurred in this stage.

With the entire original private workspace retained, the fixed sequence was:
- python scripts/run_batch.py --mode RI (independent pre-run seal required)
- independent RI audit and separate allow-RC marker
- python scripts/run_batch.py --mode RC (once, all11)
- python scripts/evaluate.py (once, fixed gates)
Do not rerun into these frozen paths. A deliberate new stage needs a separately
reviewed path/seal; the scripts correctly reject existing outputs.

## Supplementary accounting correction

report_costs.py first mistook frontend.original_count (accepted3D count) for the
original2D count in its extra-init-solve bound. Its assertion failure and script are
preserved. report_costs_rev02.py only corrects that denominator to len(original2d),
without altering evaluation/actor code or thresholds. COST_AND_SELECTION.json is
descriptive host cost/selection accounting, with no promotion role. Extensive logs
and no NN mean its timing cannot certify live throughput.
