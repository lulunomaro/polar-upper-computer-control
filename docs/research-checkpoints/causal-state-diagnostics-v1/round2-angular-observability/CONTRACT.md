# Bounded angular observability diagnosis

One default-off diagnostic addition captures each attempted/accepted lightbar
innovation, H, K, prior/posterior covariance, state, process Q, observation R,
measurement dt and speculative trial index. Existing model/association/commit
records identify exactly which updates were committed. No GT, predictor, noise,
association policy, firing or control change. Preserve the original covariance
expression for attribution; the separately qualified .eval fix is not mixed in.

Compile one diagnostic RobotModel TU and reuse all numeric-wrapper/tracker/T3B
fire/trajectory objects. Run only the exact 2501-request numeric stream with 900
measured frames from the newly output-qualified actual T3B capture. Require all
21 output fields byte-identical to the prior numeric baseline and zero detection
calls before using internal logs for causal claims. No PNG inference/render or
physics run. Preserve raw matrices and speculative/discarded trials.

Analysis separates: instantaneous observation has no direct angular-rate column;
finite historical observation geometry; covariance-mediated gain; innovation
size and selected update contribution; and fixed-CV forward model limitations.
Truth may appear only in offline evaluation against the preserved analytic case,
never as actor/gain/association input. No candidate parameter or control is chosen
from held-out/control response outcomes. Current stage uses case03 development only.
