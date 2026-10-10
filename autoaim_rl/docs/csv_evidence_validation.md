# Offline CSV evidence validation

`autoaim_rl/scripts/validate_csv_evidence.py` is a read-only, standard-library
CSV integrity and evidence inventory. It does not load models, import ROS,
train policies, align streams, infer targets, or send commands. It never grants
RL or deployment acceptance. Every result has `accepted_for_rl_or_deployment:
false`, including structurally clean files.

## Run

From the repository root:

```sh
python autoaim_rl/scripts/validate_csv_evidence.py \
  --time-basis bag_ns /path/to/export_state.csv /path/to/export_command.csv
python -m unittest discover -s autoaim_rl/tests -p test_csv_evidence_validation.py -v
```

JSON goes to stdout. Exit 2 means an input error or listed violation; exit 0 means
only that no implemented integrity checks reported a violation. **Neither exit
status establishes readiness. Never use this script as an acceptance gate.**
Missing files, invalid UTF-8 and CSV parse errors are reported per input so another
independent stream can still be inspected. Argument errors use argparse's usual
stderr and exit 2.

Time basis is mandatory: `--time-basis bag_ns` or `--time-basis ros_stamp_ns`.
Both columns, when present, are audited separately. There is no fallback from a
missing selected column and no conversion between clocks. Names ending in `_ns`
are treated as nominal integer nanoseconds, not proof of clock calibration or
capture timestamps. No joining, interpolation, offsets or reconstructed times
are produced.

Optional `--require-column COLUMN` may be repeated for a caller's schema check.
Optional `--unit COLUMN=UNIT` declarations are retained as **unverified** claims;
otherwise non-timestamp/non-flag columns have unknown units. A column's presence
or supplied unit label never validates its physical meaning.
`--source-claim TEXT` records a claim separately from computed byte length and
SHA-256. A matching hash proves only byte identity with the compared artifact,
not whether that artifact was captured on hardware, which software produced it,
or whether its descriptions are accurate. No manifests are silently trusted.

## Counting conventions

- Timestamps are parsed without floating-point conversion. Valid stamps are
  positive integer strings (optional `+`); zero, negatives, fractions, exponent
  notation and malformed text are invalid. Blank fields are missing. NaN and
  infinities are counted separately as nonfinite.
- `finite` counts every finite numeric stamp, including numerically finite values
  rejected by the integer/positive syntax contract. `valid`, `invalid`, `missing`
  and `nonfinite` partition rows.
- Duplicate values count every repeated valid timestamp after its first occurrence.
  Nonmonotonic transitions compare consecutive **valid** observations, including
  those separated by invalid rows. Sampling deltas only use adjacent rows with
  valid, strictly increasing timestamps; they never bridge invalid rows.
- Durations and delta extrema are integer nanoseconds. Median deltas are exact
  fractions. `mean_rate_hz` is an approximate JSON number calculated from exact
  integers only for entirely valid, unique, strictly increasing streams with at
  least two rows. Positive-delta statistics on damaged streams are conditional
  statistics, not a whole-stream rate. First-to-last span can be negative on a
  damaged stream and is not necessarily elapsed duration.
- Boolean columns recognize only `0`, `1`, `false`, `true`, ignoring case and
  surrounding whitespace. Other codes remain unknown, never truthy by coercion.
  The `fire`, `mode` and `aim_mode` columns retain raw enum counts. In particular,
  `fire=2` is not converted to true or interpreted as an actual physical event.
- Consecutive rows where any present `output_enabled`, `output_active` or
  `out_active` flag is false are reported with one-based data-row boundaries as
  unsuitable evidence of closed-loop actuation. Unknown/missing flags and true
  flags do not establish that actuation occurred either.
- Remaining fields receive finite/nonfinite/nonnumeric/missing counts. Nonnumeric
  fields are not automatically rejected because schemas may contain text. A unit
  declaration explicitly establishes a numeric-field contract for this audit;
  nonnumeric content in that column is a violation.
- Empty CSV records are preserved as missing rows and break sampling adjacency.
  Row counts and segment boundaries refer to CSV data records, not physical file
  lines (quoted cells can span lines). Missing acquisition samples without an
  empty record cannot be detected without a separate acquisition contract.
- Duplicate headers and short/long CSV rows are violations. Duplicate headers can
  overwrite parsed values; any summaries from such an input are diagnostic only.

## Evidence boundaries

A clean CSV cannot establish real-machine adaptation, policy performance,
controller correctness, sensor calibration, clock relationships or deployment
safety. It does not fabricate PnP results, coordinates, confidence, capture times,
or diagnostics. Separate authoritative evidence is needed for source provenance,
field semantics, units, acquisition conditions and whatever other evidence a
human review requires. This tool intentionally performs no model evaluation or
actuation-related optimization.

## Reproducible cached export audit (2026-10-10)

Two files were audited from the repository's
`build_artifacts/autoaim_multi_ekf_single_synced_20260925/` directory. Local bytes
were independently compared to the existing manifest's SHA-256 values; both
matched. The manifest is a byte-identity reference, not an independent capture
attestation. No data was repaired or synthesized.

- `export_state.csv`: 13,196 rows; SHA-256
  `97e90f42593bfb284c6b654e1d2c7bf427a2bd184dd26f501d281787e918d513`.
  Bag-clock span 60,544,908,234 ns; mean rate 217.93740191995417 Hz.
  ROS-clock span 60,545,004,343 ns; mean rate 217.9370559666259 Hz.
  Both clocks: zero missing, invalid, nonfinite, duplicate or backward stamps.
  All 13,196 `output_enabled` and `output_active` values are zero. The entire
  file is unsuitable evidence of closed-loop actuation. Units for `yaw`, `pitch`,
  their velocity fields and reference fields remain undeclared.
- `export_command.csv`: 6,055 rows; SHA-256
  `58425fa382dbc25ab9032c84c8dee439dfdc073cdb64df6194646ec88bdd0c01`.
  Bag-clock span 60,540,650,223 ns; mean rate 99.99892597288334 Hz.
  ROS-clock span 60,540,607,931 ns; mean rate 99.99899582937671 Hz.
  Both clocks: zero missing, invalid, nonfinite, duplicate or backward stamps.
  Raw `fire` counts: `0`: 5,617; `2`: 438. These are enum observations only.
  `tracking` is 1 on 1,372 rows and 0 on 4,683 rows. `valid` is 1 throughout;
  `take_over` is 0 throughout. Units for `yaw` and `pitch` remain undeclared.

Both files produced exit 2 with no supplied unit claims. State violations were
`undeclared_units` and `output_disabled_evidence`; command violation was
`undeclared_units`. This is a two-file audit, not certification of the whole
archive. No diagnostics stream was supplied to this audit; clock alignment,
original capture provenance, field semantics and physical actuation remain
unestablished. Other dated/manual recordings were not locally available to this
run and are not covered by these results.
