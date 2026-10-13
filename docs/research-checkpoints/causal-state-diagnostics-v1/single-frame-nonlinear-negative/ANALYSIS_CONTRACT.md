# Fixed-prior single-frame nonlinear objective, before numerical output

Scope: only control2.34s in the captured case03 stream, association hypothesis
model board3 from the existing diagnostic. This is a local optimization experiment,
not an online selector or evidence of physical board identity. No GT, future
measurement, image inference, model retuning or complete actor replay.

Input: identical original T2 predicted x_minus,P_minus; camera K/D, own capture
pose; two current BLUE lightbars with their same measured endpoint order. Also
retain the already computed single-pass EKF trial posterior as a second fixed
initial iterate. No other starting seeds or parameter sweep.

Objective in the original physical state x (m, m/s, rad, rad/s):
J(x) = delta(x)^T P_minus^-1 delta(x)
       + sum_{two lightbars,four pixel coordinates} (z-h_board3(x))^2 / R.
R=40 px^2. delta(theta) is wrapped once to [-pi,pi); all other state differences
are ordinary differences. h is the existing RobotSolution geometry, 15 degree
plate pitch, .135m lightbar separation, .056m height, and Brown K/D projection.
No geometry penalty or softening of the existing70 degree full-facing check.

Use L=Cholesky((P_minus+P_minus^T)/2), x=x_minus+L*u. u is dimensionless.
The prior residual is u, measurement residual is (z-h(x))/sqrt(R).
This is a smooth local chart; do not cross |theta_minus_delta|>=pi.

Exactly two fixed starts: u=0 and L^-1(x_single_EKF-x_minus). Full simultaneous
8-coordinate measurement objective, not eight or two successive independent
reuses of the same observation. Prior P is never overwritten or reduced.

Algorithm for this analysis: at most12 Gauss-Newton steps, solve
(I+J_measurement^T J_measurement) step = -J_residual^T residual.
The identity prior term makes the system positive definite. Central derivative
in u uses fixed1e-5 dimensionless step. Starting trial alpha=1, then at most7
halvings (1,1/2,...,1/128); accept only strict total-objective decrease and original
state limits/finite positive camera depth. No outcome-driven change to constants.
If no valid decreasing step exists, stop and report. If capped before convergence,
report that too. No claim of global minimum or proof that another solution cannot
exist. Report each step, fit/prior/total cost, gradient and raw state.

Model limits are the original component bounds: radii [.1,.4]m, relative height
[-.2,.2]m, vx/vy[-10,10]m/s, vz[-1,1]m/s, omega[-8pi,8pi]rad/s. No new angle-motion
bound other than staying in the defined local chart. No full-facing constraint
is imposed during optimization: after every actual iterate independently inspect
the unchanged70 degree geometry and each lightbar's13.276704... residual bound.
A partial/back-facing optimum is a negative result, not license to broaden70.

Numerical derivative uses float64 Brown projection to avoid differentiating the
float32 quantizer. Evaluate and retain the original float32 OpenCV projection at
all accepted iterates too; report disagreement, no silent replacement of production
geometry. A local full-facing iterate only supports considering a future fixed-
prior iterated correction, not adopting it. No posterior covariance update in this
experiment. Any future IEKF would derive P once from the fixed prior and final
linearization, never feed the corrected P back as another independent observation.
