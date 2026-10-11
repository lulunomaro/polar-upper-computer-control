# Follow-on proposal: ordered observations and fire-inhibited coast

This is a design review, not behavior implemented by the current output-safety patch.

## Out-of-order input remains possible

The camera callback stores the most recently arriving frame, not the frame with the newest exposure time. The worker writes its gimbal snapshot and calls AutoAim without a monotonic exposure check. Command adoption clones any non-null target; the safety helper checks only whether its timestamp is within the current 100 ms interval.

For example, at time T+50 ms, an accepted target timestamp T+40 ms can be replaced by an incoming target timestamp T+20 ms. The timestamp regresses, but both are individually fresh. This is a source-level permitted sequence, not a claim that it occurred in measured robot logs.

Checking only at the output consumer is insufficient: an old frame has already overwritten gimbal state and entered Tracker. The direct path resets smoothing on nonpositive dt and writes the older timestamp; EKF/rune paths may predict using a negative dt. A malformed future frame may also affect internal state before the final safety helper rejects its result.

Recommended separate work:

1. Add an input-stream generation plus monotonically increasing frame identifier/exposure high-water mark. Reject duplicate/out-of-order, invalid, or future exposures before updating gimbal state or entering Tracker. Reset the mark only on an explicit source/session reset, never because an old frame arrived.
2. Preserve one synchronized order check at frame consumption. If selecting the pending newest frame by exposure time, use appropriate synchronization; load/compare/store on a shared pointer without a CAS or mutex is not an atomic selection.
3. Include frame-result sequence and capture time in each AutoAim Command. Consumer checks result order independently of a model's last observation timestamp, which can legitimately be older than the processed frame.
4. Test newer→older, duplicate frames, old empty-result after a fresh observation, rejected future exposure, session reset, and unchanged state after rejection. Validate actual gimbal and Tracker histories, not only the final output flags.

## Explicit empty result may inhibit fire while retaining coast

A missed detection and a missing camera frame are different events. Retaining a cached target for bounded gimbal prediction need not retain permission to fire after a newer processed frame explicitly reports no usable observation.

Proposed command metadata should distinguish `Observed`, `NoUsableObservation`, and invalid/source-reset results, with frame order and the selected target's observation timestamp. A non-null predicted model alone does not prove a current usable observation; outpost/rune models can remain available from older corrections.

For an accepted newer explicit-empty result:

- Immediately latch firing inhibition.
- Keep the last valid target for the existing prediction/coast, without changing its observation timestamp.
- Call the shared safety tick with firing permission false. If its solve remains valid, gimbal control can continue; if solving fails, output remains fully safe.
- Do not clear the inhibition on subsequent control ticks with no new result. Only an ordered, current, usable observation may restore permission.
- At observation age greater than 100 ms, clear the target and all outputs as today. Source/mode resets should explicitly invalidate the old target rather than coast into another mode.

This is stronger than the current missing-observation shooting behavior while preserving short gimbal continuity. It requires ordered event handling first: an older successful observation arriving after a newer empty result must never re-enable firing. It also needs explicit Tracker observation validity rather than guessing from all-detection counts or a retained model pointer.

Evaluate this as a separate, labeled variant. Compare shot inhibition, target reacquisition, gimbal continuity and false-empty frequency at identical detector settings. Do not remove expiry or actual-alignment checks to recover shot-count metrics.
