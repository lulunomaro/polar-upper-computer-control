# Cache-use identity labels before execution

Each init-cache entry now retains entry_genre and tests authoritative initialization
against that entry's own genre at the same control timestamp. This still means only
same-frame/same-genre coincidence; it does not identify a specific speculative
trial's later committed result. Hit counts are actual cache lookups. The two success
log counts explicitly say same_frame_any_genre; they are contextual event counts,
not a causal per-entry join. All previous sources/seals remain untouched and unrun.
Active source is analyze_rev03.py. Two additional pure genre-index tests were added.
