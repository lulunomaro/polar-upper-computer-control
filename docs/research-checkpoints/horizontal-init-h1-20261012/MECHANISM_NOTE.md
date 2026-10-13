# Confirmed mechanism; performance pending

The exact selected stored Armor2d at control8.53s / exposure8.525s was fed to the
original linked C++ RobustPnpSolution with the archived CameraFeature. Position and
quaternion matched the recorded outer PnP values exactly, despite the fact that
RobotModel independently recomputes PnP rather than consuming that outer3D DTO.
The original RobotModel initialization center and yaw then exactly reproduced the
failed observation-conditioned candidate's recorded reset.

Original modeled four-board center set lies68.4789566705mm from the PnP board center
at its nearest board. H1's nearest distance is2.78e-17m. With the unchanged fixed
15degree orientation model, four-corner vector RMS is37.5930697px versus1.7508254px.
The leftover1.75px is real: this operation does not solve a joint constrained PnP or
make noisy observed geometry agree perfectly with the model. Original and alternative
visibility counts both1; actual final yaw unchanged. The selected board index in this
micro-test is a model label, not certified physical identity.

The initial helper micro-fixture used the C++ named INFANTRY_4 enum(value8), while
the archive's raw genre is4. Although both select the same small-armor geometry
and produce exactly the same numerical PnP/output, exact category fidelity was
corrected in a separate REV02 fixture and verified before any behavior replay.
Original code, logs and initial evidence remain. REV02 is the authoritative
mechanistic fixture; neither correction changed the actor source.

The first build gate also correctly stopped on the old stage's already-documented
micro_main.cpp revision. It now checks the old final SOURCE_FREEZE where applicable.
An accidental active BUILD.log prebuild identity was separately excluded as a
noninput in BUILD_MANIFEST_REV02; original failed gate/log/manifest remain.

Scope: baseline is the separately verified T2 full-state logging implementation.
This is not the failed neighbor rule, not the production079a controller and not
original NJUST. The seven archived inputs contain camera/observation sequences
from earlier feedback runs; fixed-observation comparisons cannot claim new hits,
closed-loop stability or superiority over an upstream full system. New test code
reads no GT. Only the standalone offline evaluator reads synthetic scene truth.
