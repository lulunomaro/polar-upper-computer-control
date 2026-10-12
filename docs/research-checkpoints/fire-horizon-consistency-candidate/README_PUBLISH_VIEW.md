Private research checkpoint only. T3A fails; T3B mechanical/isolation passes but has no new closed-loop performance claim. Original camera/model/binary archive assets are not included. Source and test content is unchanged; selected provenance/log records use @WORKSPACE@ as a logical dependency root. PUBLISH_VIEW_PROVENANCE.json maps original and published SHA256 values. This view does not authorize production replacement.

## Layout and shortest mechanical rerun

The Git location `docs/research-checkpoints/fire-horizon-consistency-candidate/` is a publication location, not a self-contained build root. Copy it into a NEW writable directory as `WORKROOT/fire-horizon-consistency-candidate/`; the scripts resolve `WORKROOT` from this placement. Restore the already-provided frozen dependencies alongside it:

- `WORKROOT/autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/{candidate,shims,deps}` (the frozen 079a source/test headers and compiler/include tree)
- `WORKROOT/autoaim-benchmark-repro/headless_rebuild/deps/usr/lib/x86_64-linux-gnu` (compatible yaml-cpp/OpenCV shared libraries)
- `WORKROOT/ballistic-fire-review/build-candidate/{trajectory_solution.cpp.o,shoot_evaluator.cpp.o,printer.cpp.o}` (original compatible sanitizer objects; B recompiles trajectory and reuses only the latter two)

A C++23-capable g++, Python 3, Eigen/OpenCV/yaml-cpp headers and ASan/UBSan runtimes are required. Reused old objects mean this is a minimal module rebuild, NOT a clean independent full-project build. Original PNGs, detector weights and formal replay dependencies are not included in this mechanical publication. `@WORKSPACE@` and `@PYTHON_RUNTIME@` in provenance/logs are descriptive logical roots, not executable shell variables.

From the fresh `WORKROOT` copy:

```sh
python fire-horizon-consistency-candidate/t3a/build_tests.py
ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1 \
  fire-horizon-consistency-candidate/t3a/test_build/baseline \
  fire-horizon-consistency-candidate/t3a/test_build/baseline_snapshots.tsv \
  > fire-horizon-consistency-candidate/t3a/test_build/baseline_result.log 2>&1
# The T3A command is expected to exit 1. Keep that exit/result; do not stop or erase it.
python fire-horizon-consistency-candidate/t3b/build_tests.py
ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1 \
  fire-horizon-consistency-candidate/t3b/test_build/baseline \
  fire-horizon-consistency-candidate/t3b/test_build/baseline_snapshots.tsv \
  > fire-horizon-consistency-candidate/t3b/test_build/baseline_result.log 2>&1
ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1 \
  fire-horizon-consistency-candidate/t3b/test_build/candidate \
  fire-horizon-consistency-candidate/t3b/test_build/candidate_snapshots.tsv \
  > fire-horizon-consistency-candidate/t3b/test_build/candidate_result.log 2>&1
python fire-horizon-consistency-candidate/t3b/build_position_test.py
python fire-horizon-consistency-candidate/t3b/build_isolation_test.py
python fire-horizon-consistency-candidate/t3b/analyze_mechanism.py
```

For each repeat, use another fresh WORKROOT copy and retain stdout, stderr and exit status. The scripts write local build/results files; do not run them in the frozen evidence directory. Repeated wall timing and binaries may differ by host/compiler and are not expected to reproduce hashes of the archived binaries. Do not treat recomputed result hashes as the original signed hashes. The original T3A partial snapshot tail is an expected consequence of its failing `std::exit` assertion, documented in the checkpoint report.
