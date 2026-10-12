# Independent review: causal diagnostic instrumentation

Bounded PASS for diagnostic-only source and existing numeric replay; final publication freeze must match reviewed bytes.

- Read the new audit header and all 14 conditional instrumentation blocks. Stripping those blocks gives exact T2 RobotModel source SHA256 4e7ac62e766f2f6b045f7cc94be8bc4c590ca1475d64519d2533a462dc1ef75e. Reviewed candidate SHA256 92e9f52cce26e63fa7dbc9d0c04d82457365db3b92967e5a7bd4171824330b9b.
- Independently ran metadata unit binary: initialization, discarded speculative copy, committed rebuild, failed init, cloning/new instance, overflow and scope exit passed.
- Independently recomputed raw off/on output equality: 501 requests, all 21 native fields byte-identical; detector never executed and inference_calls always zero. 478 tracking and 49 shoot outputs are recorded decisions, not physical shots/hits.
- Independently checked 123 replay and 76 lifecycle commits: selected trial matches committed instance/basis/theta/omega/accepted; trial state is speculative, committed state is not; counters monotonic. Lifecycle covers one failed commit and one reinitialization commit; both variants report 90 existing checks.
- Audit state metadata is not fed to tracking/control math. Instance allocation and logging are macro guarded, default off. No truth target positions, future observations, or newly inferred detections introduced. Existing numeric replay remains explicitly separate from the formal image-input benchmark.

Limits: single known prefix, no new inference/render/physics, no new closed-loop or hit-rate claim. Not all real-model lifecycle branches covered. Mixed reused sanitizer objects do not establish full new-TU sanitizer coverage. Enabled synchronous stderr logging has unqualified timing impact; output equality does not prove real-time behavior. Log emission is not an atomic cross-thread record protocol. No production deployment endorsement.

Independent outputs: SOURCE_AUDIT.json, OUTPUT_AUDIT.json, metadata_unit.log, verify_outputs.py. Author source and output freeze must be checked before publication.
