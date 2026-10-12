T3B case03 reversal result, independently reconstructed from original PNG/UID archives.
T2: TTK6.609077668s; first-life36 launches/15 effective; fixed20s window64/15.
T3B: TTK12.535015272s; first-life56/15; fixed20s window68/15.
Regression: TTK+5.925937604s, first-life+20 launches, full-window+4, no additional effective hits.
First-life non-effective launches21 to41; do not conflate the small full-window increase with maintained efficiency. Neither non-effective launches nor non-armor contacts are automatically free-flight misses.
The original25.01s run is complete,901PNG/2501control ticks preserved. No tuning/reseed/rerun. Case05 remains pending and is still required. Known-seed development evidence only; no production or generalization approval.
Workspace paths redacted. These reports do not replace exact executable locks; original private raw archive remains authoritative.

Archive-only offline recomputation:
Restore the complete original archive layout at <archive_root>/autoaim-t3b-stage1-regression/ and <archive_root>/autoaim-t3b-stage1-analysis/, with the separately frozen autoaim-t2-stage1-analysis and all sources/raw paths named by SOURCE_SNAPSHOT.json. This small Git view alone cannot supply those dependencies or stand in for the original path-bound lock.
From the archive root, with the original archived environment available:
  python3 autoaim-t3b-stage1-analysis/test_summary_integrity.py
  python3 autoaim-t3b-stage1-analysis/summarize_t3b.py --out /tmp/t3b_recomputed_unique.json
Use a new output path; the summarizer refuses overwrite. The test mutates only private temporary copies and does not render or re-run a scored actor.
RESULTS_AFTER_CASE03.json is the immutable point-in-time case03 checkpoint, with case05 not_run. A later call to build()/the summarizer reads current complete archives and may include case05; it must not be presented as the earlier checkpoint. Compare case03 fields by pair_id, and use the later RESULTS_FINAL.json for terminal two-case results.
