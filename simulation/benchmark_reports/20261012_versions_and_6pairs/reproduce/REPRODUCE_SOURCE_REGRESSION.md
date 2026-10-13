# Reproduce the six-pair source regression

## Scope and fixed identities

This is the new portable timing-v4 synthetic benchmark. It is not a reconstruction of the lost historical v3 runner. The older code is `40f7af130d076bcabab98613bd66745f81c7f643`; the newer code is `079a7fe29966fe467630f0c4ab8c3ed075edaad9`. The newer source combines the muzzle-origin/numerical-fallback fix, guarded tracking fix and a native exposure fix; the exposure component is not used by this headless path.

The real official 0526 detector model SHA256 is `b53470b42a5778aca8f3382ebe3c623482599cbf8ebad2e9a0dcc0c7f42c9255`. The model is downloaded from the fixed official source by each archive's bootstrap and verified. No substitute detector or ground-truth target feed is allowed.

The complete production sources, wrapper, common plant, scene, tests, dependency hashes, fetch/build scripts and saved events are in these separately retained archives:

- Older timing-v4: `自瞄40毫秒对齐首配对_完整源码原始日志_29发15有效.zip`, archive SHA256 `ebf68b411ee79e7521c9bf6379b819446d30f8a04882b5319ef73f491af46a39`.
- Newer source: `新源码079a7fe首例回归_完整源码与事件_首杀35发15有效.zip`, archive SHA256 `4f6506d07f73992169f27613a67046922d2e8d897c4ce3ef5b329be8d25feed8`.

Keep both extracted archives read-only as evidence. The six cases are in `SOURCE_REGRESSION_HELDOUT_01.json`, SHA256 `b5f19c89239f3fcb803e5741a7e5f351a6b892ce8e1281442142e009defa3320`. It is an immutable pre-run plan; its original `registered_not_executed` label is not a live completion tracker. Actual status comes from `PROGRESS.json` and `COMPLETED.json`. The plan copied scenario records from the earlier baseline matrix, so their original `variant_order` names include upstream. The explicit top-level source pair and execution-order rule govern this experiment; the bridge checks scenario fields and alternates older/newer order.

## 1. Rebuild in clean local directories

Supported tested build platform: Linux x86_64, Debian 13, GCC14, OpenCV4.10 and yaml-cpp0.8. Use a Linux environment on other operating systems. The current bootstrap requires Python 3 with venv, g++, dpkg-deb, OpenCV C++ runtime/development libraries, yaml-cpp, Eigen and working EGL/Mesa. Install official system prerequisites deliberately; bootstrap does not silently run sudo or alter host settings. Its own pinned SDK, Debian package and Python dependency downloads are in `headless_rebuild/DEPENDENCY_DOWNLOADS.json` and `requirements_runtime.lock`.

From each extracted root, create a fresh destination outside that archive:

```sh
python3 scripts/prepare_fresh_workspace.py --output /absolute/path/fresh_baseline
# Execute from the newer extracted root for the second command:
python3 scripts/prepare_fresh_workspace.py --output /absolute/path/fresh_latest
```

Then, from each fresh root:

```sh
python3 headless_rebuild/bootstrap.py --jobs 4
```

This verifies source identities, downloads hash-locked official assets, builds both real native adapters and runs the real detector/protocol smoke checks. No old executable or qualification is copied. It will refuse to overwrite a historical qualification or follow shared-resource links. Preserve any failure output; do not remove integrity checks to make a result pass.

## 2. Establish this computer's own qualification

Return to the supplemental directory containing this guide (or use the helper’s absolute path). Use the helper delivered beside this guide. It writes both unit-suite outputs to the filename required by the frozen qualifier, then runs two independent short closed loops per requested source and freezes the resulting local hashes:

```sh
python3 qualify_relocated_workspace.py --root /absolute/path/fresh_baseline --role baseline
python3 qualify_relocated_workspace.py --root /absolute/path/fresh_latest --role latest
```

The older root tests both candidate and upstream; the newer root qualifies only its candidate. `--dry-run` only lists commands and does not prove a test passed. The helper refuses an existing execution lock or reused qualification output directory. The original latest-root README omitted the required unit-log redirection; this helper supplies it without altering the frozen benchmark or algorithms.

A fresh source-only structural copy was checked for all 262 newer production files, and helper dry-run/syntax were checked. This supplementary helper has not itself been executed through another full clean bootstrap/closed-loop qualification. The underlying build and qualifier commands were executed in the original workspaces. There has been no second physical computer test.

## 3. Run all six registered pairs

From the directory containing this guide and registration:

```sh
python3 run_registered_source_regression_v2.py \
  --baseline /absolute/path/fresh_baseline \
  --latest /absolute/path/fresh_latest \
  --plan SOURCE_REGRESSION_HELDOUT_01.json \
  --out /absolute/path/new_regression_results
```

The v2 bridge first binds each role to its exact source manifest/commit/spec identity and rejects duplicated or swapped roots, then verifies the fixed plan, all common plant/adapter source bytes, both local execution locks, and all resolved shared candidate configuration hashes before and after each run. It does not require another computer's binary to have the same hash; that computer's exact binary, dependencies and runtime hashes are recorded in its new evidence. Use a fresh, nonexistent output directory for this reproduction. The v2 bridge refuses an existing episode directory without a summary, but an existing completed summary is reused after identity checks without automatically validating every raw archive. Because the historical runner writes its summary before its final event archives, a late archive failure can leave a completed-looking summary with missing raw logs. Do not resume such a directory on summary status alone: first check that there is no failure.json, all original images and gzip streams exist and parse, then run the independent UID/HP audit below. All12 original episodes were independently checked for full raw closure. This is a documented resume limitation, not a promise that v2 automatically rejects every partial archive.

Each episode has 2s warmup, a 20s scoring launch window [2,22), and settlement through 25.01s. Fire command levels are transported for 40ms, with immediate safety inhibition and actual launch-time gun pose. This is the reference-parameter model, not the deployed YAML or a measured firmware latency. The optical synthetic domain remains unqualified; these cases are code regression diagnostics, not hardware performance claims.

## 4. Independently compare evidence

```sh
python3 summarize_source_regression.py --root /absolute/path/new_regression_results \
  --plan SOURCE_REGRESSION_HELDOUT_01.json --out /absolute/path/all_results.json
```

It retains every registered row, including failed, missing and right-censored outcomes. It separates total launches, geometric armor contacts and effective damage. First-life shot counts are the launch cohort before death; a late impact from that cohort remains linked to its launch UID. Absolute death timestamp and elapsed scoring time are separate. A no-kill episode is right-censored at 20s, not assigned a fictitious death.

The supplemental strict comparator checks the same source and case across hosts. Run it from the supplemental directory:

```sh
python3 strict_comparator_review/compare_cross_host_strict_v1.py /old/episode /new/episode \
  --atol 1e-8 --rtol 1e-7 --out /absolute/path/cross_host_drift.json
```

It reads actor/environment plus launches, resolutions, contacts, referee, fire transport and feeder attempts. Integer timestamps/counts, booleans, UID strings, event order and categorical fields are exact; only float values use declared numeric tolerances. Changed pixel hashes are separately reported. A tolerated float drift is still not an exact repeat or proof of equivalent performance. It refuses to overwrite output. The frozen original `analysis_tools/compare_cross_host.py` is retained as historical source but has looser integer-time handling and omits the two fire-event logs; do not use that older tool as strict equivalence proof.

The supplemental comparator passed 19 pure-data unit cases, including one-nanosecond changes, queue ordering, feeder flags and UID differences; it also read an existing same-host repeated qualification pair and found all eight event streams exact. No new simulation or another physical computer was used for these checks.

Different GPUs can produce different raster inputs. Statistical replication means running every registered seed on each host, then reporting each stratum and censored case, not selecting the closest run. Two seeds per stratum provide only descriptive variation, not a general superiority or significance claim.

## 5. Fixed-pixel native source replay

For a cheaper separation of source determinism from rendering, restore every saved PNG volume into the corresponding episode's `input_frames/`, alongside its saved `actor.jsonl.gz`. Each volume has exact filename/SHA manifests and the archive filename/SHA index identifies the full set. Never mix images from another source's closed-loop trajectory.

```sh
/absolute/path/fresh_latest/.venv/bin/python replay_saved_actor_inputs.py \
  --source-root /absolute/path/fresh_latest --run /absolute/path/saved_latest_episode \
  --spec /absolute/path/fresh_latest/headless_rebuild/configs/candidate_spec.json \
  --out /absolute/path/new_pixel_replay
```

This verifies decoded BGR hashes, uses the original exposure pose and integer control timestamps, and compares native actor outputs. Both original seed1729 source trajectories were replayed on the same host for 2501 ticks and 901 images with zero output differences at zero numerical tolerance. This is source-I/O evidence only: reusing old physical impacts after a changed source output would not be a valid closed-loop score.

The original running six-pair bridge is retained unchanged for provenance. Its invocation used the correct distinct source roots, verified in the saved execution bridge and every result. A supplemental v2 entry adds fail-closed protection against a future caller accidentally supplying the same root twice; do not resume an old v1 output directory with v2. Keep source_identity_preflight.py beside both supplemental entry scripts. Run without python -O or PYTHONOPTIMIZE.

## 6. Independent UID and static-contact audit commands

These are standalone CLI scripts, not unittest modules. From the supplemental directory:

```sh
python3 independent_auditors/verify_uid_lifecycle_evidence_v3.py /absolute/path/episode [/absolute/path/another_episode]
python3 independent_auditors/test_uid_lifecycle_v3_static.py /absolute/path/baseline_with_static_contact [/absolute/path/another_episode]
```

The static-contact fault test requires its FIRST argument to contain a real recorded world-static contact with target_id=null, for example the saved baseline40f7 `nominal_5m_p2pi_none_s8191/user_07pitch_rebuilt` episode (UID0:6 hit fixture_floor). An arbitrary episode with no static contact is not a valid fixture. The test modifies records in memory only and verifies16 rejection cases; it must not be run via unittest discover. The auditor supports the declared nominal17mm/no-supply protocol; unsupported conditions intentionally fail rather than being silently accepted.
