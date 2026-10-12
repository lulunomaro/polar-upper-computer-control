# Preserved near-distance synthetic diagnosis

This private research checkpoint preserves the frozen 122-file diagnosis and its source freeze, plus the independent scope report and already-existing repository-data search. The original records are unchanged locally. This is a bounded synthetic diagnosis, not a proven cause or repair of the physical camera problem and not a dynamic closed-loop/hit-rate result.

The unchanged detector rejects centered 20 cm and 30 cm synthetic frames at the initial confidence filter; the centered 50 cm frame passes detection/PnP/current single observation. Ideal-corner injections are downstream isolation tests only. The exploratory shared-process tracking bit can retain earlier state after a rejected current observation. The later independent-per-case tests avoid this ambiguity. No threshold or production code was changed.

## Published identities

Only the common local workspace root in 30 historical text files is replaced by the logical token `@WORKSPACE@`. Image bytes, numerical results, source behavior and algorithm parameters are unchanged. `PUBLICATION_IDENTITY.json` records original and published SHA-256 values. The original `SOURCE_FREEZE.json` still identifies original evidence, not the redacted copies. Its historical pending-review field is not rewritten; `independent-review/REVIEW_CURRENT.json` records the later bounded review.

## Reproduction limits

This is not a clone-and-run complete build. Exact external source objects, model, OpenVINO/OpenCV/runtime dependencies and their hashes are described by the historical build manifests. No model, library, object or executable is included. To reproduce, materialize the required external inputs and the documented same-level directory layout, resolve `@WORKSPACE@` to your new working root in copied historical configuration/requests/build records, and use new output directories. Historical identity hashes remain historical; a relocated build needs its own identity and qualification. The token is not automatically expanded by these scripts. Do not overwrite archived outputs. Use ordinary Python without `-O`, `-OO`, or `PYTHONOPTIMIZE` for assertion-based historical checks.

The seven raw MuJoCo images and the labeled comparison are synthetic research evidence. Camera calibration-to-current-sensor resolution/ROI/lens, blur and defocus are unverified. No real-world hardware equivalence is claimed. Existing September repository logs are referenced by path/blob only rather than duplicated; they concern a different recorded distance and do not provide corresponding original image bytes.
