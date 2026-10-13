# Postformal T2 cases 5/6 diagnosis

This is an additional, offline analysis checkpoint after the six-case results.
All ten original analysis files are preserved byte-for-byte. It does not change
the signed scores, executed candidate, original images, control policy or tuning.
The ground-truth target geometry is used only for retrospective diagnosis and
must never become an online control input. Conditional direction substitutions
are not counterfactual scored hits.

The original CONTRACT's statement that four archives are “included” means that
all four completed case/variant archives are covered by the analysis. Their raw
logs, images, model/native binaries and fixture dependencies are **not included**
in this Git packet. A clone alone cannot reproduce the computations.

## Required external layout

Arrange independently obtained, hash-matching original material below one local
working root:

- `autoaim-t2-stage1-regression/`: `runtime/`,
  `registration/T2_REGRESSION_PLAN.json`, `headless_rebuild/`, `formal_results/`
- `autoaim-dynamic-benchmark-stage1/formal_results/runs/`: archived 079a runs
- `autoaim-t2-stage1-analysis/<new-empty-diagnostic-directory>/`: copy only the
  two Python scripts and `CONTRACT.md` from this packet here before recomputing

The scripts derive the working root from this relative directory layout. They
need Python 3 with NumPy and the frozen `dynamic_revision.motion` implementation
under the external `runtime/` tree. Do not use Python `-O` or `PYTHONOPTIMIZE`:
assertions are part of the original archive-consistency checks.

From the new diagnostic directory, run in this order:

```sh
python3 diagnose_launch_geometry.py > LAUNCH_GEOMETRY_DIAGNOSTIC.log
python3 check_recorded_path_clearance.py > RECORDED_PATH_CLEARANCE.log
```

The JSON outputs use exclusive creation. Keep the directory fresh; do not delete
or overwrite this packet's saved outputs or any failed attempt. New outputs
contain a new timestamp, so whole-file byte equality is not the reproduction
criterion. Compare the input hashes and deterministic numerical fields separately.

## Input identity

`DIAGNOSTIC_MANIFEST.json` binds the original analysis scripts and saved results.
`LAUNCH_GEOMETRY_DIAGNOSTIC.json` → `files` records SHA-256 values for frozen
motion, native entry, fire-control and plant implementations. Each of its four
`rows[].raw_sha256` maps binds the actor, launch, resolution, contact, referee,
case and summary inputs. `RECORDED_PATH_CLEARANCE.json` binds the preceding
geometry output and its own analysis script. All hashes must match before using
an output as a reproduction of this checkpoint.

No new native inference, renderer or match was run for this analysis. Internal
selected-plate/branch/attack-point/state/covariance/flight-time telemetry is missing;
the documented timing/association hypotheses remain hypotheses, not proven fixes.
