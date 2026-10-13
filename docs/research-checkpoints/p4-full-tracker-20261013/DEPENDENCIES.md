# External identities, not bundled runtime dependencies

The recorded scripts assume the original workspace layout. They are immutable
research scripts, not portable new CLI releases. Do not remove identity gates or
fill absent files with substitutes to make them run.

Required outside this Git selection:
1. P1 source/pixel_refinement.hpp and original pixel-rule dependencies.
2. Original headless adapter_clock.hpp, T2 candidate headers, unchanged detector,
   pose-estimator/tracker/fire-control support objects, build compiler and dynamic
   libraries. Robot/PnP/cache changed source is included; legacy common code is not.
3. Original candidate.yaml/candidate_executor.yaml and b53470 model weights;
   no configuration parameter is replaced by this checkpoint.
4. Eleven fixed sensor streams with frame0 empty plus900 positive exposures per
   stream, exposure pose/K/D, associated recorded images, all2501 control requests.
   Zero NN in replay still uses images for P1 refinement.
5. R0/RI/full RC outputs, complete prior contracts, large pre-run inventories and
   geometry/omega/recovery reference readers needed for full independent reruns.

EXTERNAL_IDENTITIES.json extracts a small named-source/build/config subset of the
original RC pre-run inventory. The original full10383-item inventory is included
in the full Library archive, not duplicated here. This small subset is not a new
complete dependency lock and does not grant runtime qualification.

The source selection is useful to inspect the exact implementation and reproduce
its pure checks; full replay requires the exact external artifacts. Original
failed candidates, stage freezings and raw results remain retrievable by the full
archive hash and their recorded earlier sources. Do not treat omission as success
or relabel a historical failure.
