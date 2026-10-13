# One-line covariance symmetry repair candidate

Only change the exact frozen T2 RobotModel covariance average to an explicitly
evaluated temporary: (0.5*(P+P.transpose())).eval(). No Q, gate, predictor,
association, model, calibration or hardware setting changes. Work in an independent
candidate; do not replace any frozen actor, main branch or deployment.

Compile exactly one new RobotModel TU with the original off flags. Reuse every
other object. For the numeric comparison both actors use the same diagnostic
numeric wrapper and original T3B fire/trajectory/tracker objects. Baseline model
object is byte-identical to the T2 model used by original T3B. This qualifies a
shared T2 RobotModel repair in that explicitly T3B numeric combination, not a
complete T2-image or new closed-loop performance run.

Use only the newly captured, output-qualified actual T3B case03 900 measured
observations and all 2501 original requests. Do not reuse the older combined
trajectory. Existing PNG files may be decoded by the numeric wrapper for image
shape, but detector_executed must remain false and inference_calls zero. Exposure
zero must remain rejected. Empty saved lightbar lists are required by the numeric
schema. No ground truth enters either actor.

Run baseline and candidate serially. Retain every one of the 21 native fields,
all raw outputs and every differing leaf (including last-bit floats). Do not
normalize away changes or promise equality. Classify control, firing, lifecycle,
metadata and numerical changes separately. Both wrappers intentionally declare
the numeric diagnostic identity. Also compare baseline against the corresponding
original T3B image actor: only runner_identity, detector_executed and inference_calls
are declared protocol differences; every other field must be compared exactly.
Unexpected baseline-vs-original differences limit same-trajectory fidelity and
must be disclosed, never silently excluded.

Run the existing complete 90-check RobotModel lifecycle fixture for baseline and
candidate, reusing original geometry/test objects; run the already-built rounding
microtest with its source/binary identity verified. Existing fixture instrumentation
is partial ASan/UBSan only; the new native model object is not sanitizer-instrumented.
Record commands, hashes, times and failures. No detector inference, rendering,
new physical loop, threshold search or performance claim. Stop at this repair
qualification and independent review; do not expand to new algorithms.
