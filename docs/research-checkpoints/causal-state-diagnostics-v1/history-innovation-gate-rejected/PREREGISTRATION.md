# Single history-innovation gate hypothesis, before counting triggers

This is design and read-only trigger distribution only. No controller patch,
actor execution, inference, physics or threshold search is authorized here.
Do not revive the failed two-frame angular-acceleration compensation.

## One fixed minimal hypothesis

Insertion point: T3B has already computed the complete original T2 boundary aim.
Before copying a successful incoming solution over yaw/pitch/attack/center/flight
seconds, permit that overwrite only when the following historical-model gate
passes. Otherwise leave every original T2 value intact and run the original
shoot evaluator on those values. Never implement fallback by setting shoot=false.
Keep the single original evaluate_armor/hysteresis update; pure incoming trials
must not mutate it. Direct, degraded and single-point paths remain identical.

Allowed inputs: current model identity, basis, point count, finite committed
pre/post theta and omega for the most recent two real measurement corrections,
commit counters, existing update_count/correction_consistent, the already computed
original boundary flight time+increment H, and abs(original pre_aim_offset) W.
No truth, scene label, shot outcome, future measurement or tuning lookup.

Require genuine matching instance/basis on both consecutive commits, four-point
current model, existing association-prior maturity (update_count>=10 and consistent)
on both, valid finite values and positive H and W. Missing data means T2 fallback.
Set dtheta_j = abs(wrap(theta_after_j-theta_before_j));
domega_j = abs(omega_after_j-omega_before_j).
Use the fixed historical correction envelope
U(H) = max(last two dtheta) + H*max(last two domega).
Permit incoming overwrite only if U(H) < W. Existing T3B solve validity/front-entry
bracket still must pass. No threshold sweep, scale factor or outcome-dependent
window is allowed. W is the existing steering window, not a modified hit box.

This is a falsifiable heuristic, NOT a statistical uncertainty bound or proof of
future constant-velocity validity. A stable biased estimate can have tiny updates.
Angular historical agreement cannot certify vertical extrapolation or future
reversal. The two-commit window is frozen now rather than selected from results.

## Trigger data and missing-data treatment

1. Actual T3B case03, newly qualified identical-output trace: genuine generation
and pre/post corrections available. Count full controls, boundary controls,
successful incoming attempts, gate decisions, and original shot subset separately.
2. Previously frozen T2-input case03/05/06 fire traces with their own transaction
records and paired T3B fixed-input trial records. These are different original
trajectories; NEVER join them to actual T3B shot times. Their missing genuine
instance/basis means the strict gate falls back. Also count an explicitly labeled
observable-continuity proxy using same genre and consecutive update counters,
solely to see whether the innovation statistic separates the regimes. Proxy
counts do not authorize activation or claim generation qualification.
3. Existing constant/older-combined numeric trace is a different tracker baseline
without corresponding T2 fire window. Mark exact gate eligibility unavailable;
do not manufacture an H/window or call it stable/constant qualification.

Report every denominator and trace identity; no hit-rate recomputation. On saved
paired fixed inputs, report how often the proxy would still choose a successful
T3B response differing from the original T2. Do not treat that response splice as
a closed-loop controller result.

## Acceptance required before any future activation

- Unit/state invariants: invalid/missing/old generation and failed history use
  complete T2 output; all off/direct/degraded/single-point cases are exact T2;
  one hysteresis update only; no numerical predictor or firing-window change.
- Fixed-input mandatory gate: matched full native response contracts and complete
  original request streams; stable/constant and reversal must produce exact T2
  responses before considering a rendered regression. Any changed reversal
  controls defeat this stringent proposed fallback acceptance, regardless of
  whether some individual phase errors improve. Report it as failure, no retune.
- Vertical case: all original shots/outcomes remain in reporting, compare complete
  T2/T3B/hybrid commands and true judge ledgers. Preserving some T3B mask entries
  cannot establish preserved vertical benefit. Any eventual closed-loop test must
  retain T3B's previously measured vertical first-kill and damage/ammo result and
  not worsen T2 on constant/reversal, using identical seeds/rules/run windows.
- No new held-out seeds are consumed by these development records. A future
  independent closed-loop stage, separate authorization and preregistered test
  split are required. No score claim or promotion from trigger distributions.

If current records cannot establish reliable separation, keep T2 as the default
candidate; T3B remains an explicitly separate research option. Do not force fusion.
