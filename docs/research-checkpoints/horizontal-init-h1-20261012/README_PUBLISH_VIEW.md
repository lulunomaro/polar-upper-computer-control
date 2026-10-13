# Private H1 research checkpoint

Current conclusion: geometric mechanism confirmed; seven-stream per-case non-regression
qualification REJECTED. Read README.md (author README_REV02) and the final independent
review. Six streams improve and one worsens1.473mm; no closed-loop/hit/production claim.
The first counting prose remains in history/README_INITIAL.md and is explicitly corrected
by LIFECYCLE_COUNTING_CORRECTION.md: recorded reset shifts.45s→.17s, total count unchanged.

Algorithm source, tests and all numeric performance values are unchanged. Historical
machine-root strings in metadata/logs are replaced by literal @WORKSPACE. Every mapping
has separate original and published SHA256 values; original freezes refer to original
archive bytes, not to redacted copies. No original seal is represented as a hash of a
changed published file. The author275-file freeze remains as an original identity record.

This is a source/evidence subset. It excludes original PNGs, ONNX/other model weights,
compiled actors/.o files/runtime libraries, complete event streams, large input seal and
raw row arrays. EXTERNAL_DEPENDENCIES lists exact7 request/GT/baseline/shot assets and
hashes; BUILD_MANIFEST_REV02 records the original reused objects. No third-party binary
assets or credentials are included. Full archives must be separately supplied; this view
alone cannot reproduce native7stream replay after clone. @WORKSPACE is not expanded by
historical scripts. Those commands are audit records, not a portable installer. A migration
must explicitly restore paths and re-establish new identities before execution.

Portable helper test only, with C++23 and Eigen already available:

    g++ -std=c++23 -O1 -fsanitize=address,undefined -Isource -I<EIGEN_PARENT> test_horizontal.cpp -o helper
    ASAN_OPTIONS=detect_leaks=0 ./helper

All result scripts use exclusive creation: never replay into the archived output directory.
The screenshot/window-blocked platform task is unrelated and absent from this checkpoint.
