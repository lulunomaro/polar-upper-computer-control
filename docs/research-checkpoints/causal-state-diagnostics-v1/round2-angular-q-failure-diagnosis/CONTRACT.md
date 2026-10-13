# Diagnose the frozen failed Q candidate, do not tune it

Use only the already saved actual T3B case03 measured900frames/2501requests.
One additional candidate RobotModel TU with default-off diagnostic blocks and one
numeric replay, zero detector inference/render/physics. Require stdout21fields
byte-exact against the frozen failed candidate before attributing any events.
All original model/fire/association parameters and continuousQ constants unchanged.
Reuse previously output-qualified baseline innovation trace; independently require
its model commits to equal the current T2 baseline before comparing internal data.

Capture actual applied processQ (not the unchanged template context.noise_process),
prior/post P/state, H/K/innovation/S/R and measured pixel coordinates. Enable the
already existing transaction trace for selected/trial actual pixel assignment,
score and covariance. No GT in actor. GT may only describe errors afterwards.

First-difference chronology uses selected semantic anchor/bars, not just the
ordinal selected trial. Small floating state differences at .06s alone do not
prove they caused later failure. Find whether continuous error/measurement geometry
precedes selected association changes and the3s rebuild; distinguish temporal
precedence from a controlled counterfactual causal proof. No new repair is adopted
without specific evidence; no Q scan or new candidate parameter in this stage.
