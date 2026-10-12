# One-pass original T3B case03 diagnostic capture

Inputs are frozen T3B case03, all 2501 original requests and 901 original PNGs,
including original own exposure pose and camera calibration. No rendered image,
parameter, model, firing gate, output decision or input measurement is replaced.
The existing source gate should reject exposure zero and run 900 detector calls.
No ground-truth data enters this executable.

The new capture wrapper starts from the exact original main.cpp and adds only the
existing tracker_frame measured-armor log block under an opt-in trace macro.
There is no numeric-input bypass in this wrapper. Original runner_identity and
all native response semantics remain. Removing the added macro block recovers
main.cpp byte for byte. One wrapper TU may be compiled; RobotModel is not compiled
again. Link original existing T3B objects, swapping only this wrapper and the
already-tested macro-on diagnostic RobotModel object. The macro-off diagnostic
RobotModel object must equal the original T3B object before any inference.

Exactly one original PNG inference pass is authorized. Preserve raw requests,
raw outputs, stderr, input/object/binary hashes and measured durations. Require
all 21 native fields exactly equal to the original actor at every one of the
2501 requests. No identity field may be ignored or normalized. The three simulator
transport-added fields are not native fields and are explicitly removed only
from original expected envelopes. Stop on the first actual mismatch or process
failure, keep evidence, and do not attribute logs to the original ten failing
shots. No automatic image retry is authorized by this contract.

Only after successful equality may existing original per-shot decision times be
joined to these logs for generation/association/predict/correct diagnosis. Truth
is evaluation-only; it is not a replacement for saved measured armor input.
Optional later pure-numeric replay uses captured observations, never reruns PNG
inference. Capture itself is a same-input offline diagnostic, not closed-loop
physics, new performance scores, real-time qualification or hardware operation.
