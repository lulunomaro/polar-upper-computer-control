# Strict saved-log cross-host comparator v1

This supplementary stdlib tool does not modify either frozen source tree. It
reads saved logs only: no model, source actor, simulation, rendering, installation,
network access, or hardware is used.

Run from any directory:

```sh
python3 /absolute/path/strict_comparator_review/compare_cross_host_strict_v1.py \
  /old/episode /new/episode --atol 1e-8 --rtol 1e-7 \
  --out /absolute/path/new_cross_host_report.json
```

Required inputs are `summary.json`, `actor.jsonl.gz`, `environment.jsonl.gz`, and
the JSON-gzip arrays `launches`, `resolutions`, `contacts`, `referee_events`,
`fire_transport`, and `fire_attempts`. Both summaries must identify a completed
episode with the same variant, case SHA, and protocol. Rebuilt binary hashes may
differ; each input summary's asset hashes are retained in the report.

All integer values, booleans, JSON types, UIDs, array/event ordering, and image
SHA hashes are exact. Only float values receive numeric tolerance. Every
nonzero float difference is counted, including within-tolerance drift. Paths and
wall-clock costs are excluded by the explicit keys `path`, `wall_seconds`, and
`wall_time_s`. Pixel differences are counted separately and are strict
differences. Reported summary counts, score windows, and first-kill fields are
also compared. All input file SHA256 values are recorded and checked again
after comparison to detect concurrent changes.

Outputs use exclusive creation and never replace an existing report. Exit 0
means an exact functional match or float-only drift; distinguish these using
`classification`. Exit 1 means strict differences or out-of-tolerance float
drift. Exit 2 means missing/invalid input or an existing output. No result claims
equal performance, a new closed-loop score, or cross-hardware qualification.

Run the data-only tests:

```sh
python3 -B -m unittest discover \
  -s /absolute/path/strict_comparator_review -p 'test*.py' -v
```

Tests use disposable JSON/gzip fixtures. Their results validate comparison
control flow only. They are not model, algorithm, or host qualification evidence.
