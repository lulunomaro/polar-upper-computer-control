# Independent bounded EKF correctness review

PASS for the19-file audit evidence and unapplied one-line research proposal. Verified frozen texts and local binaries before re-running the existing tiny alias and H tests. Recomputed605 actual trace dt/continuity checks and3,025 interior F finite-difference coefficients from preserved records. H harness contains the exact current method and independently uses OpenCV projection;288 matrices/12,672 elements pass at the fixed tolerance. These are bounded interior/numeric checks, not pathological-state, full runtime or hardware qualification.

Read the original fixed upstream file directly at https://github.com/Alliance-Algorithm/rmcs_auto_aim_v2/blob/4f4340956a989b0d3ecd4fbd94b1e72a301293cd/src/module/tracker/model/robot.cpp . Its bytes match the pinned local source except tool-added terminal newline; local SHA256d59478a240b77cf5c293a74b38e6c13f2895a9a300a5d888958c96d843d4315f matches the original manifest. The self-transpose assignment is present in both that upstream snapshot and current T2. No claim about latest upstream.

The tiny alias test independently reproduces4.440892098500626e-16 residual asymmetry; explicit .eval() produces the expected symmetric average. The proposal is one assignment-line change only, not applied to production. It is a real numerical hygiene issue inherited from upstream, with no evidence that it causes reversal failures or that fixing it improves hit rate. Full compiled RobotModel regression has not been done.

Fixed Q per predict demonstrably depends on call frequency. With no established continuous-time noise-unit contract, missing dt scaling is not proven erroneous. Clamped dynamics versus interior F is an approximation, not a demonstrated cause here. Keep all source and model parameters unchanged.

No detector inference, image render, physics or full controller rebuild was performed by this reviewer. Next actual prerequisite for accepting the one-line fix is a separately scoped complete RobotModel regression and preserved original outputs/score comparison; geometry/real-sensor calibration and cross-machine qualification remain separate gaps.
