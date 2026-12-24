# The math behind it

This page is for readers who want the equations. Each section ends with what it means in practice. [What is GTSAM?](what-is-gtsam.md)
explains the same ideas without them.

## The most likely estimate

Every fact is a **factor**: a function \(r_i(x)\) of some of the unknowns \(x\) that is zero when the unknowns agree with the
measurement, and a covariance \(\Sigma_i\) that says how sure the measurement is. With Gaussian noise, the most likely unknowns are the
ones that minimize the sum of the squared, weighted errors:

$$
\hat{x} = \arg\min_x \sum_i r_i(x)^\top \Sigma_i^{-1} r_i(x)
$$

GTSAM solves this by Gauss-Newton steps. Its incremental solver, iSAM2, keeps the factorization of the problem between loops and
updates only what the new factors touch.

**In practice:** every standard deviation you configure is a weight. A fact's pull goes with the inverse of its variance: doubling a
standard deviation quarters its weight.

## Poses and their errors

A pose \(T\) is a rotation and a translation in 3D (the group SE(3)). Poses cannot be subtracted like numbers, so an error between two
poses is the 6-vector that turns one into the other,

$$
\xi = \operatorname{Log}\left(T_a^{-1} T_b\right) = (\omega_x, \omega_y, \omega_z, t_x, t_y, t_z),
$$

rotation first, in the frame of \(T_a\). Uncertainty lives in the same space, so a pose's covariance is 6×6, in the order roll, pitch,
yaw, x, y, z.

An odometry step from time \(i\) to \(j\) measures the motion \(\Delta T_{ij}\), and its factor is

$$
r_{ij} = \operatorname{Log}\left( \Delta T_{ij}^{-1} \, T_i^{-1} T_j \right).
$$

When several steps fall between two grid poses, they are composed, and their covariances are carried through each later step's motion
(by its adjoint) and added.

**In practice:** a step's standard deviations are in the robot's own frame at the start of the step: x is forward, y is left.

## Projecting a corner through the lens

A corner \(p\) of a tag, in the tag's frame, lands in the camera's frame at

$$
P = \left(T_{\text{field}\to\text{robot}} \, T_{\text{robot}\to\text{camera}}\right)^{-1} T_{\text{field}\to\text{tag}} \, p,
$$

expressed in the optical frame (z forward, x right, y down). Its normalized image point is \((x, y) = (P_x / P_z, P_y / P_z)\), and the
lens bends it by the 8-coefficient model PhotonVision calibrates (OpenCV's rational model), with \(\rho^2 = x^2 + y^2\):

$$
\begin{aligned}
k &= \frac{1 + k_1 \rho^2 + k_2 \rho^4 + k_3 \rho^6}{1 + k_4 \rho^2 + k_5 \rho^4 + k_6 \rho^6} \\
x' &= x k + 2 p_1 x y + p_2 (\rho^2 + 2 x^2) \\
y' &= y k + p_1 (\rho^2 + 2 y^2) + 2 p_2 x y \\
u &= f_x x' + c_x, \qquad v = f_y y' + c_y
\end{aligned}
$$

The factor's error is the predicted pixel \((u, v)\) minus the detected one, with the camera's pixel standard deviation. Every
quantity in the chain (the robot's pose, the mount, the tag's pose, the calibration and the camera's time offset) can be an unknown, so
the same factor serves localization, field learning and calibration. The model is used only out to the radius where it stays
one-to-one (beyond it the polynomials fold back); a frame whose corners the estimate places beyond it, or behind the camera, is rejected
as out of view.

**In practice:** the calibration must be the one for the resolution the camera runs at.

## Limiting the pull of a bad corner

Each corner's error, divided by its standard deviation, goes through the Huber loss instead of being squared:

$$
\rho(e) = \begin{cases} \tfrac{1}{2} e^2 & |e| \le c \\ c\,|e| - \tfrac{1}{2} c^2 & |e| > c \end{cases}, \qquad c = 1.345
$$

Inside \(c\) it is ordinary least squares; beyond it, the corner's pull stops growing. At 1.345 the estimate keeps 95% of least
squares' efficiency when nothing is wrong.

**In practice:** a corner that slips past the gate cannot drag the pose far. `huberThreshold` rarely needs changing.

## The gate

Before a frame is added, its corners \(z\) are compared with the ones predicted from the current estimate, \(\bar{z}\). With \(H\) the
derivative of the predicted pixels by the robot's pose and \(P\) the pose's current covariance, the disagreement expected by chance is

$$
S = H P H^\top + \sigma^2 I,
$$

and the frame is rejected when

$$
d^2 = (z - \bar{z})^\top S^{-1} (z - \bar{z}) > \chi^2_{k}(0.999), \qquad k = 8 \times \text{the number of tags in the frame}.
$$

Because \(P\) is in \(S\), an uncertain pose accepts larger disagreements than a sure one.

**In practice:** `frameGateProbability` sets the quantile. Raising it toward 1 accepts more; lowering it rejects more.

## What the uncertainty means

At the solution, the covariance of the unknowns is the inverse of the information matrix, \(\Sigma = (J^\top W J)^{-1}\), where \(J\)
is the derivative of all the errors and \(W\) their weights. The result reports the newest pose's 6×6 block, and the field-frame
standard deviations come from rotating its translation part into the field: \(\Sigma_{\text{field}} = R \, \Sigma_t \, R^\top\).

If the noise models are right, the true position is within one standard deviation about 68% of the time per axis, and within two about
95%. The library's tests check that the reported uncertainty matches the real error in simulation.

**In practice:** the standard deviations can weigh the pose in another estimator, or gate an action such as shooting until the pose is
sure enough.

## Keeping a window: marginalization

Poses older than the window (`smootherLagSeconds`, 2 s) are removed. Removing a variable \(a\) from a Gaussian problem leaves the
others with the information

$$
\Lambda' = \Lambda_{bb} - \Lambda_{ba} \Lambda_{aa}^{-1} \Lambda_{ab}
$$

(a Schur complement), which becomes one fact about the remaining variables. So the window starts from everything that came before it,
and its cost stays fixed however long the robot runs.

**In practice:** a longer window lets late information correct more of the past, at the cost of time and memory per loop.

## The odometry noise formula

[`GTSAMOdometryStepBuilder`](../using/odometry.md#the-step-builder) gives each step standard deviations from what is known about it:

$$
\begin{aligned}
\sigma_{\text{translation}} &= f \left( a \sqrt{\Delta t} + b \, L + g \, r + m \, |\delta\psi| \right) \\
\sigma_{\text{rotation}} &= f \left( a_\theta \sqrt{\Delta t} + b_\theta \, |\Delta\theta| + j \right)
\end{aligned}
$$

with \(\Delta t\) the step's duration, \(L\) its length, \(r\) the kinematic residual (what the module displacements disagree on), \(\delta\psi\)
the wheels' yaw change minus the gyro's, \(\Delta\theta\) the step's rotation, \(j\) the gyro-jump term on a step across a gyro reset, and
\(f\) the collision factor during a collision (1 otherwise). The floors grow with \(\sqrt{\Delta t}\) because independent errors add up in
variance: over one second, fifty 20 ms steps give the same uncertainty as two hundred and fifty 4 ms steps.

**In practice:** the values are fitted from logs by [`gtsamcalibrator --fit-noise`](../calibration/calibrating-a-robot.md#the-odometry-noise).

## Learning, priors and the gauge

An estimated quantity starts from its configured value with a prior: a factor that holds it there with the prior's standard deviation.
The data then moves it and shrinks its uncertainty. A quantity is reported as **tightened** when some standard deviation fell below half
its prior's, which means the data, not the prior, decided it.

A field's map needs one more thing. Moving every tag and the robot together by the same rigid motion changes no corner at all, so the
corners alone cannot pin the map down. The **gauge** does:

- **AVERAGE:** every tag keeps a prior at its layout pose, so the map is pinned where the layout is on average.
- **REFERENCE_TAG:** one tag is held at its pose (its x, y and yaw, or all of it), and the map is pinned to that tag.

**In practice:** a learned map is right relative to its own tags; where it sits as a whole is set by the gauge. See
[learning the field](../using/learning.md#gauges).

## Camera time offsets

A frame stamped at \(t\) may really have been captured at \(t + \delta\). The pose at the real time is the pose at \(t\) moved by the
robot's velocity for \(\delta\), so the derivative of a corner by \(\delta\) is its derivative by the pose times the velocity. The
velocity is the odometry's average over the 50 ms on each side of the frame, which keeps one noisy step out of it.

**In practice:** a time offset can only be told apart from a mount error while the robot moves, and best while it turns in place both
ways in view of a tag.
