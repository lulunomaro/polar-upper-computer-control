# Portable fixed-input entry v2

Status: path relocation and byte-identity dry-run verified. This is an incremental reproducibility repair for the frozen T2/T3B research, with no change to either algorithm, formal actor, physics, scoring, or recorded results.

The historical redacted manifests used `@WORKSPACE` as documentation while the old scripts still read machine paths. This new consumer entry expands its own explicit logical roots and verifies the actual files. It does not interpret the old redacted build scripts as executable manifests.

## One command after supplying the dependencies

Python 3.10+ standard library only. Download the previously saved private ZIP files listed in `ARCHIVE_INPUTS.md` to one folder. Separately supply the exact model and native runtime files in `EXTERNAL_DEPENDENCIES.json` under the runtime layout below. Then run from any current directory:

```sh
python3 /path/to/this-checkpoint/portable_replay.py \
  --archives-root /path/to/downloaded-private-zips \
  --workspace-root /path/to/new-inputs \
  --runtime-root /path/to/prepared-runtime \
  --profile t3b \
  --output /path/to/new-verification-report \
  --dry-run
```

The output directory must be new. No file is downloaded; no package is installed; no native actor is executed by this command. Already present matching inputs are retained. Existing differing inputs are rejected, never overwritten. Missing dependencies yield exit 2 and a `failure.json` identifying each missing logical file. Successful verification yields exit 0 and `verification.json` containing resolved paths, hashes and all three input counts.

`--archives-root` imports only hash-registered PNGs, request logs, actors and configs from the supplied ZIPs. It checks the complete required archive hashes before importing a member, then verifies each extracted member. It will not extract model/runtime files, unrelated members, symlinks, or arbitrary archive paths. Without this flag, all inputs must already have the normalized layout.

## Layout and what is supplied

```text
workspace-root/
  cases/<each of the three registered case names>/actor.jsonl.gz
  cases/<case>/input_frames/<registered frame_id formatted as six digits>.png
runtime-root/
  actors/rmcs_formal_t3b               [existing private full-raw archive]
  actors/rmcs_formal_t2                [needed only for profile t2]
  configs/candidate.yaml              [existing private archive, original bytes]
  configs/candidate_executor.yaml     [existing private archive, original bytes]
  models/shenzhen-0526.onnx            [separate input, NOT in these ZIPs/Git]
  lib/<181 listed file aliases>       [separate inputs, NOT in these ZIPs/Git]
```

This Git checkpoint contains source, tests, identity manifests and small reports. It contains no camera image, actor binary, third-party model weight, runtime library, Library identifier, access URL, credential, or private source map. Existing private Library ZIPs supply 2703 original T2 PNGs, three 2501-request streams, original configs and frozen actors. `ARCHIVE_INPUTS.md` gives all 17 available archive names, sizes and hashes; only 16 are needed for t3b. Frame identifiers are not contiguous 0–900: each manifest lists its exact 901 original names. The original T2 streams are intentionally used for both profiles. Later T3B closed-loop images are not substituted.

The 182 external files total 307,597,044 bytes: the original simulation model plus 181 native loader/library file aliases. The model is 4,359,932 bytes, SHA-256 `b53470b42a5778aca8f3382ebe3c623482599cbf8ebad2e9a0dcc0c7f42c9255`. The fixed-commit original model URL and pinned OpenVINO archive reference are recorded in `EXTERNAL_DEPENDENCIES.json`; these come from the original download record and the local bytes have been rehashed. Link availability was not freshly tested here. That OpenVINO archive does not supply the complete system-library closure. Obtain the exact remaining files from a compatible x86-64 Linux installation or a separately prepared dependency bundle. Every expected alias, byte count and hash is listed; a different local version is rejected rather than silently accepted. No turnkey image of this runtime is included.

The new NUC archive/model is outside this contract. Its model bytes were unavailable at this checkpoint, and a YAML width/height alone does not establish an ONNX graph shape or an actual running configuration.

## Path and identity rules

- `@WORKSPACE@/…` and plain relative asset paths resolve under `--workspace-root`; `@RUNTIME@/…` resolves under `--runtime-root`.
- Main-manifest `parts` resolve relative to the main manifest's directory, independent of the shell current directory. Their hashes are verified before loading.
- Absolute manifest paths, traversal, backslashes, unknown/unexpanded tokens and symlinks escaping a root are refused.
- Original config bytes are unchanged. Their relative `../models/shenzhen-0526.onnx` lookup is checked against the supplied model.
- Original requests and images are immutable. A replay request is a copy with only the original `time_s` restored and the image path relocated. The input contains no observation injection.
- Identity checks use explicit exceptions, not Python `assert`, so the consumer checks do not disappear under optimization.

## Verification performed

`UNIT_FINAL.log`: 30 standard-library tests passed. These cover both profiles, three-case parsing, invalid/missing/hash-mismatched assets, relative roots, fragment identity, traversal/symlink refusal, archive whitelist and no overwrite, and a mocked process launcher proving dry-run does not launch a native program.

`RELOCATION_SELFTEST.json`: actual supplied archive members and external dependencies were tested in two newly created layouts with unrelated workspace/runtime names. Each t3b pass verified 2891 assets, all 2703 PNGs and 7503 requests; their ordered logical identities matched exactly. The t2 profile also passed. Four real-input negative runs rejected missing model, native dependency, original PNG and incorrect model hash. Native actor executions, inferences and renders were all zero. `selftest_relocation.py` documents this author-side check; rerunning it requires a caller-supplied local source map and original archive roots. The private source map is not part of the publication.

```sh
python3 -m unittest discover -s /path/to/this-checkpoint/tests -v
```

These are two relocations on the current host. They do not demonstrate a second machine's ABI, inference determinism, performance, hardware timing, or closed-loop scores. The exact frozen binary identities remain in the manifest. No old algorithm/qualification artifact was edited.

## Optional native replay is not qualified by this checkpoint

`--run-replay` is an explicit, separate mode. It first performs the same verification, then uses the explicitly supplied Linux loader and library directory to run the selected frozen actor against the original PNGs and compare canonical values of all 21 native response fields. It does not render, run physics, or rescore. This branch was not executed in the relocation stage; its behavior on a new machine, plugin discovery and ABI compatibility still require an independent execution/identity check before relying on it. Do not use a successful dry-run as that check. Keep any failed run and use a new output directory for the next attempt.

The historical build manifests remain source provenance, not portable build commands. This release is not a clean-from-source build system and does not promise that cloning the research directory alone supplies the required private inputs or external runtime.
