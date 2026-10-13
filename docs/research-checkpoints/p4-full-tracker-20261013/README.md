# P4 full-tracker research checkpoint — REJECT, retain T2

This is an isolated private research snapshot. It changes no production defaults,
main branch, physical rules, thresholds or firing decisions. P4 passed its earlier
PnP-only gates, but the complete tracker candidate passed only **5 of11** registered
stream gates and is rejected. Keep the qualified original T2 behavior.

## Included and omitted

Normal text source/test files, contracts, compact per-stream scores, selected
independent review summaries and an exact selection manifest are included under
records/. Their original bytes and relative stage layout are preserved.
No gzip/base64 payload, binary, model, private image, large input inventory, raw
actor log or redundant per-row evaluator data is added to Git. These omissions
are deliberate and do not erase the failed experiments.

The full archived stage is privately preserved in Library as
P4自瞄研究_完整阶段原件.zip,203807346 bytes,
SHA256 f4281cdf09b666d8c2098e5cf97bc325fc79ecd99dc3c966839a6f162ff509b5,
Library libfile_ccd34837bc0c8191bbb4124108dab403. It contains all327 RC final
records,47 diagnosis records and37 fixed-probe records plus audits/source/history
for554 original files and one delivery manifest. SELECTION_MANIFEST identifies
the precise source/archive relationship. Historical blocked-Git statements remain
historical; user authorization was restored after those records were frozen.

## Coherent source roles and runtime limits

- autoaim-p4-tracker-integration-v1/source: frozen Robot/cache/PnP integration;
  p4_init_cache_rev02.cpp is active. Its predecessor is retained for identity.
- integration/wrapper: frontend transaction, cache logging and tracker diagnostics.
- autoaim-p4-tracker-rc-v1/wrapper: final RC main and init dual-table transaction;
  original-frame fallback is complete and late identity failure stops before output.
- autoaim-p4-same-prior-probe-v1/wrapper/main.cpp: diagnostic macro only, never a
  replacement algorithm. Source difference is MAIN_ONLY.patch.
- Tests and build/replay/comparison scripts are retained for inspection and
  reconstruction with the dependencies in DEPENDENCIES.md. Their old absolute
  source paths/build identities were not silently rewritten.

This is not independently buildable or a turnkey replay package. The P1
pixel_refinement.hpp, original T2/NJUST-derived headers/objects, adapter_clock.hpp,
OpenCV/Eigen/ONNXRuntime dependencies, frozen config/weights and saved sensor images
must be recovered from their original qualified sources at the recorded hashes.
The large original PRE_RUN_SEAL and build inputs are in the full archive; raw R0
and still-earlier references may require their earlier private stage archives.
No image inference, simulation, compilation or control validation was rerun while
preparing this publication. A read-only integrity check is supplied separately.

One self-contained standard-library test scope included here is:
  python -m unittest discover -s records/autoaim-p4-same-prior-probe-v1/tests -v
Its14 previously passed comparisons test typing/IEEE and trace boundaries, not
full tracker behavior. Original compile/actor/evaluator entries need the omitted
external dependencies; do not run them assuming this Git snapshot contains all.

## Results and scope

- Full baseline/isolation preserved27511×21 outputs and Robot state/P exactly;
  cached initial/timeout/both internal reinitialization paths have scoped evidence.
- RC:11 exposure geometry scores improved,10 future geometry scores improved;
 06combined future geometry and five omega scores worsened;5/11 overall pass.
- Full4-model coverage loss is not tracking=false. First correct sign is not
  sustained recovery. The original fixed gates were not relaxed.
- All11 diagnosis found no target-genre actual init ranking switch attributable
  to extra P4 ranking; temporal selection correlations are not a uniform cause.
- Fixed same-prior probe: reverting only13.84s refinement did not remove the
 13.87s lightbar rejection. It does not identify the entire earlier cause.

Read records/autoaim-p4-final-delivery-v1/开始阅读.md, RC SUMMARY.json and the three
independent FINAL_REVIEW.json files. The local next-step note proposes only
historical prior/innovation diagnosis; no new candidate or holdout was run.
