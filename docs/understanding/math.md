# The math behind it

This page states the estimation problem the localizer solves and the models it uses. The notation follows Dellaert and Kaess,
*Factor Graphs for Robot Perception* (2017).

## The estimation problem

Each factor $i$ has a residual $r_i(x)$ on a subset of the unknowns $x$, zero when they agree with its measurement, and a noise
covariance $\Sigma_i$. Under Gaussian noise, the maximum a posteriori estimate is the solution of the nonlinear least-squares problem

$$
\hat{x} = \arg\min_x \sum_i \lVert r_i(x) \rVert^2_{\Sigma_i}, \qquad \lVert r \rVert^2_{\Sigma} = r^\top \Sigma^{-1} r .
$$

GTSAM linearizes the residuals at the current estimate and solves the resulting sparse linear system, one Gauss-Newton step per
update. Its incremental solver, iSAM2, maintains the factorization (a Bayes tree) between loops: new factors re-eliminate only the
cliques they affect, and variables are relinearized when their estimate has moved past a threshold (checked every `relinearizeSkip`
updates). The localizer factors by QR rather than Cholesky, which stays well conditioned when an uncertain reset is chained to precise
odometry. While tags or cameras are estimated, each clique takes over a large factor on all of them that is triangular already; the
library's elimination keeps that triangle and folds only the clique's new rows into it, instead of factoring the whole matrix again,
which gives the same factorization up to rounding in about a third of the time.

**In practice:** every configured standard deviation is a weight. A factor's weight is its inverse covariance, so doubling a standard
deviation divides its weight by four.

## Poses and their errors

Poses are elements of SE(3). The error between two poses is expressed in the tangent space through the logarithm map,

$$
\xi = \mathrm{Log}\left(T_a^{-1} T_b\right) = (\omega_x, \omega_y, \omega_z, t_x, t_y, t_z) \in \mathbb{R}^6,
$$

rotation first, in the frame of $T_a$, following GTSAM's convention. Pose covariances are defined in the same tangent space: 6×6, in
the order roll, pitch, yaw, x, y, z, in the body frame.

An odometry step from time $i$ to time $j$ measures the motion $\Delta T_{ij}$, and its factor's residual is

$$
r_{ij} = \mathrm{Log}\left( \Delta T_{ij}^{-1} \, T_i^{-1} T_j \right).
$$

Odometry arrives faster than the 50 Hz pose grid, so the steps between two grid poses are composed into one factor. Composing
$\Delta T_{ik} = \Delta T_{ij} \Delta T_{jk}$ propagates the covariance to first order through the adjoint of the later motion:

$$
\Sigma_{ik} = \mathrm{Ad}_{\Delta T_{jk}^{-1}} \, \Sigma_{ij} \, \mathrm{Ad}_{\Delta T_{jk}^{-1}}^\top + \Sigma_{jk} .
$$

A step only partly inside the interval contributes its motion and its covariance in proportion to the time it covers.

**In practice:** a step's standard deviations are in the robot's frame at the end of the step (for a step of a few milliseconds, the
same as at its start): x forward, y left.

## Reprojection through the lens model

A corner $p$ of a tag, given in the tag's frame, is expressed in the camera's frame as

$$
X_c = \left(T_{\text{field}\to\text{robot}} \, T_{\text{robot}\to\text{camera}}\right)^{-1} T_{\text{field}\to\text{tag}} \, p .
$$

The mount $T_{\text{robot}\to\text{camera}}$ is in WPILib's camera frame (x forward, y left, z up), and so is $X_c$. The lens model
takes the optical frame (z forward, x right, y down), which is a fixed change of axes away:

$$
X = R_{\text{optical}} \, X_c = (-X_{c,y},\; -X_{c,z},\; X_{c,x}), \qquad
R_{\text{optical}} = \begin{pmatrix} 0 & -1 & 0 \\ 0 & 0 & -1 \\ 1 & 0 & 0 \end{pmatrix} .
$$

Its normalized coordinates $(x, y) = (X_x / X_z, X_y / X_z)$ pass through
OpenCV's rational distortion model, the 8-coefficient model PhotonVision calibrates, with $\rho^2 = x^2 + y^2$:

$$
\begin{aligned}
\kappa &= \frac{1 + k_1 \rho^2 + k_2 \rho^4 + k_3 \rho^6}{1 + k_4 \rho^2 + k_5 \rho^4 + k_6 \rho^6} \\
x' &= x \kappa + 2 p_1 x y + p_2 (\rho^2 + 2 x^2) \\
y' &= y \kappa + p_1 (\rho^2 + 2 y^2) + 2 p_2 x y \\
u &= f_x x' + c_x, \qquad v = f_y y' + c_y
\end{aligned}
$$

The residual is the predicted pixel $(u, v)$ minus the detected one, with an isotropic noise of the camera's pixel standard deviation.
Every quantity in the chain (the robot's pose, the mount, the tag's pose, the intrinsics and the camera's time offset) can be a variable
of the factor, so one factor serves localization, field learning and calibration, with analytic Jacobians for each. A frame's corners
form one factor (one per tag when tags are estimated and the capture time is exact); when its whitened rows $[A \mid b]$ outnumber its
columns, they are compressed
by QR to as many rows as columns before they reach the smoother, which loses nothing. The distortion model is used only within the
radius where the distorted radius still increases with $\rho$; past it the rational model folds back, and a frame whose corners the
estimate places there, or behind the camera, is rejected as out of view.

**In practice:** the calibration must be the one for the resolution the camera runs at.

## The robust loss

Each corner's residual, whitened by its standard deviation, enters through the Huber M-estimator instead of its square:

$$
\ell(e) = \begin{cases} \tfrac{1}{2} e^2 & |e| \le c \\ c\,|e| - \tfrac{1}{2} c^2 & |e| > c \end{cases}, \qquad c = 1.345 ,
$$

applied to the norm of the corner's 2-vector and solved by iteratively reweighted least squares. Within $c$ it is least squares;
beyond it, a corner's influence stops growing. For a scalar residual, the value 1.345 keeps 95% asymptotic efficiency relative to least
squares under Gaussian noise.

**In practice:** a corner that passes the gate cannot move the pose far. `huberThreshold` rarely needs changing.

## The frame gate

Before a frame is added, its stacked corners $z$ are compared with the corners $\bar{z}$ predicted from the current estimate. With
$H$ the Jacobian of the prediction with respect to the robot's pose and $P$ the pose's marginal covariance, the predicted
innovation covariance is

$$
S = H P H^\top + \sigma^2 I + \sum_q H_q \Sigma_q H_q^\top ,
$$

where the sum runs over the frame's estimated quantities $q$ (an estimated tag, mount, intrinsics or time offset) with their marginal
covariances; correlations between them are neglected. A camera's [capture-time noise](#capture-time-noise) adds one more term. The
frame is rejected when

$$
d^2 = (z - \bar{z})^\top S^{-1} (z - \bar{z}) > \chi^2_{n}(0.999), \qquad n = 8 \times \text{the number of tags in the frame} .
$$

$P$ is the newest grid pose's marginal covariance, recomputed at most every `covarianceIntervalSeconds`, and propagated through the
odometry from its own time after an uncertain step, such as a bridged gap. Because it is part of $S$, the gate widens when the pose is
uncertain (after a reset, or a long time without frames) and narrows when it is well determined; an uncertain estimated tag likewise
widens the gate for its own frames.

**In practice:** `frameGateProbability` sets the quantile: closer to 1 accepts more, lower rejects more.

## The reported uncertainty

At the solution, the covariance of the unknowns is approximated by the inverse of the information matrix,
$\Sigma \approx (J^\top W J)^{-1}$, with $J$ the Jacobian of all residuals and $W$ their weights (the Laplace approximation).
The result reports the marginal covariance of the newest pose, moved to the newest odometry time with the composition rule above, and
the field-frame standard deviations rotate its translation block into the field frame: $\Sigma_{\text{field}} = R \, \Sigma_t \,
R^\top$.

When the noise models are right, the true position lies within one standard deviation about 68% of the time per axis, and within two
about 95%. `ScenarioTest.reportedUncertaintyMatchesTheRealError` checks this in simulation
([71.1% and 96.5%](../results/simulation.md#uncertainty)).

**In practice:** the standard deviations can weight the pose in another estimator, or gate an action until the pose is well enough
determined.

## Marginalization

Poses older than the window (`smootherLagSeconds`, 2 s) are marginalized. Eliminating variables $a$ from a Gaussian with information
matrix $\Lambda$ leaves the remaining variables $b$ with the Schur complement

$$
\Lambda' = \Lambda_{bb} - \Lambda_{ba} \Lambda_{aa}^{-1} \Lambda_{ab},
$$

which becomes one dense linear factor on the variables adjacent to $a$. That factor is fixed at its linearization point when it is
created, the standard approximation of fixed-lag smoothing; in exchange, the problem's size, and so the cost per loop, is bounded.

**In practice:** a longer window lets late information correct more of the past, at the cost of time and memory per loop.

## The odometry noise model

[`GTSAMOdometryStepBuilder`](../using/odometry.md#the-step-builder) assigns each step its standard deviations from the step's own
quality signals:

$$
\begin{aligned}
\sigma_{\text{translation}}^2 &= \phi^2 \left( a^2 \, \Delta t + b^2 \, L + g^2 \, \frac{e_k^2}{\Delta t}
  + m^2 \, \frac{\delta\psi^2}{\Delta t} \right) \\
\sigma_{\text{rotation}}^2 &= \phi^2 \left( a_\theta^2 \, \Delta t + b_\theta^2 \, |\Delta\theta| + \sigma_{\text{jump}}^2 \right)
\end{aligned}
$$

with $\Delta t$ the step's duration, $L$ its length, $e_k$ the kinematic residual of the least-squares chassis fit to the module
displacements, $\delta\psi$ the wheels' yaw change minus the gyro's, $\Delta\theta$ the step's rotation, $\sigma_{\text{jump}}$ a
term applied only to a step across a gyro reset, and $\phi$ the collision factor while a collision is flagged (1 otherwise). In the two
quotients $\Delta t$ is at least 1 ms.

The steps' errors are taken as independent, so their variances add up, and each term is built so that the sum over an interval does not
depend on the number of steps it is cut into. The floors, the length and the rotation are random walks in time, distance and angle.
With $e_k = \dot e_k \, \Delta t$, a slip whose residual grows at the speed $\dot e_k$ contributes
$g^2 \, \dot e_k^2 \, \Delta t$: a random walk in time whose density follows the slip's speed, and the same for $\delta\psi$. A
fraction of a step has that fraction of its variance, which is how the localizer splits a step at a frame's capture time.

What does depend on the rate is the part of $e_k$ and $\delta\psi$ that is not a slip: the sensors' noise and unequal sampling times do
not shrink with the step as a slip's share does, and $\Delta t$ in the denominator weighs them more at a high rate. On recorded matches
of two swerve robots, thinned from 250 Hz, values fitted at 250 Hz predicted a standard deviation over 0.5 to 2 s of 0.85 to 0.95 times
its size at 100 Hz, and 0.80 to 0.93 times at 50 Hz. A term linear in $e_k$ (a random walk in the distance slipped) varies less with the
rate, but predicted the odometry's real errors on those matches a little worse on average, whatever the rate.

A module's displacement in the fit is the chord of the arc it drives while it steers at a steady rate from $\theta_0$ to $\theta_1$: with
$d$ its drive distance change and $\Delta$ the steering change wrapped to $(-\pi, \pi]$, a length of
$d \, \sin(\Delta / 2) / (\Delta / 2)$ along $\theta_0 + \Delta / 2$. The end angle's direction is off by $\Delta / 2$, an error of first
order in the steering change, which the chord does not have. For $|\Delta| > \pi / 2$, and with `isMidpointSteeringAngleEnabled` off, the
displacement is $d$ along $\theta_1$.

With `moduleSlipRejectionSpeedMetersPerSecond` set to $v$, the translation of a step whose rotation is the gyro's $\Delta\theta$ is
not the fit's. Module $i$ at $(x_i, y_i)$ with displacement $m_i$ implies the translation $t_i = m_i + \Delta\theta \, (y_i, -x_i)$,
and the step's translation $t$ is their weighted mean with Cauchy weights $w_i = 1 / (1 + \lVert t_i - t \rVert^2 / (v \, \Delta t)^2)$,
iterated six times from the median of each coordinate. $e_k$ and $\delta\psi$ stay those of the least-squares fit.

The step's motion is the robot's, not the wheels'. With $v_w$ the wheels' velocity over the step (from $t$ or from the fit), $v$ the
robot's and $s = v_w - v$ the slip, all in a frame that does not turn with the robot, the tires give

$$
\dot v = \min\!\left( \frac{\lVert s \rVert}{\tau}, \, a_{\max} \right) \frac{s}{\lVert s \rVert}
$$

with $v_w$ constant over the step. The slip keeps its direction, and its size first falls at $a_{\max}$ until it is $\tau \, a_{\max}$,
then decays as $e^{-t / \tau}$; the translation is $v_w \, \Delta t$ less the slip's integral, in closed form, so cutting a step into
parts changes nothing. Under a steady acceleration $a$ the slip settles at $\tau a$.

| Symbol | `OdometryStepConfig` field |
| --- | --- |
| $a$, $b$ | `translationStandardDeviationFloorMetersPerSquareRootSecond`, `translationStandardDeviationMetersPerSquareRootMeter` |
| $g$, $m$ | `kinematicResidualSpeedGainSquareRootSeconds`, `yawMismatchSpeedGainMeterSquareRootSecondsPerRadian` |
| $a_\theta$, $b_\theta$ | `rotationStandardDeviationFloorRadiansPerSquareRootSecond`, `rotationStandardDeviationRadiansPerSquareRootRadian` |
| $\tau$, $a_{\max}$ | `wheelGripLagSeconds`, `wheelGripMaximumAccelerationMetersPerSecondSquared` |
| $\sigma_{\text{jump}}$, $\phi$ | `gyroJumpRotationStandardDeviationRadians`, `collisionStandardDeviationFactor` |

**In practice:** the coefficients are fitted from logs by
`gtsamcalibrator odometry --fit-noise` or `robot --fit-noise` (see
[the odometry noise](../calibration/calibrating-a-robot.md#the-odometry-noise)).

## Whole-tag shifts

With `tagShiftStandardDeviationPixels` $s$ set, the four corners of a tag also share an error along each image axis,
$\epsilon_x, \epsilon_y \sim \mathcal{N}(0, s^2)$, on top of their own of $\sigma$. Along one axis the corners' covariance is then

$$
\Sigma = \sigma^2 I_4 + s^2\, \mathbf{1} \mathbf{1}^\top ,
\qquad
\Sigma^{-1} = \frac{1}{\sigma^2} \left( I_4 - \frac{\beta}{1 + 4 \beta}\, \mathbf{1} \mathbf{1}^\top \right),
\quad \beta = \frac{s^2}{\sigma^2} .
$$

The mean of the corners, which is where the tag is in the picture, has the variance $s^2 + \sigma^2 / 4$, and the differences between
them, which hold the tag's size and shape, keep $\sigma^2$. For $s \gg \sigma$ a tag's bearing is thus known to $s$ pixels however many
corners it has, while its distance is known as well as before.

The factor whitens the rows of each tag by $\Sigma^{-1/2}$, a rank-one change per axis like that of the
[capture time](#capture-time-noise), and takes the corners' Huber weights at the whitened residuals. One bad corner therefore counts
against its whole tag: with a shift set, the robust loss turns down the tag, not the corner. The gate adds the same term to $S$.

**In practice:** see [pixel noise](../using/cameras.md#pixel-noise).

## Estimated quantities, priors and the gauge

An estimated quantity has a prior factor at its configured value, with the configured standard deviations. A quantity is reported as
**tightened** when one of its standard deviations has fallen below half its prior's: the data, rather than the prior, determined it.

Without further constraints, a map of tags is not observable as a whole: a common rigid motion of every tag and every robot pose leaves
every reprojection residual unchanged. The floor factor removes the out-of-plane part of that freedom, which leaves a common planar
motion (x, y and yaw). The **gauge** fixes it. In both gauges every estimated tag has a prior at its layout pose; they differ in what
else holds the map:

- **AVERAGE:** nothing else, so the map's placement is that of the layout on average.
- **REFERENCE_TAG:** one tag is also held at its layout pose, entirely or in x, y and yaw only, to 0.1 mm and 0.1 mrad
  (`referenceTagHoldStandardDeviation`), which dominates the other tags' priors: the map is placed relative to that tag.

**In practice:** a learned map is accurate relative to its own tags; where it sits as a whole is set by the gauge. See
[learning the field](../using/learning.md#gauges).

## Camera time offsets

A frame stamped at $t$ is taken to have been captured at $t + \delta$. The pose at that time is the pose at $t$ advanced by the
robot's body-frame velocity $\nu$ for $\delta$, so the residual's Jacobian with respect to $\delta$ is its Jacobian with respect to
the pose multiplied by $\nu$. The velocity is the odometry's average over the 50 ms on each side of the frame, which keeps a single
noisy step out of it.

**In practice:** a time offset is separable from a mount error only while the robot moves, and best while it turns in place in both
directions with a tag in view.

## Capture-time noise

A frame's timestamp can also be off at random, by $\epsilon \sim \mathcal{N}(0, \sigma_t^2)$ that all the corners of the frame share.
To first order a corner's whitened residual is then $r_i + \dot{r}_i\,\epsilon$, where $\dot{r}_i = \partial r_i / \partial t$ is the
corner's image velocity, whitened. The frame's error is the least over $\epsilon$ of its corners' robust loss with the prior of
$\epsilon$:

$$
E = \min_{\epsilon} \left[ \sum_i \ell\!\left(\lVert r_i + \dot{r}_i\,\epsilon \rVert\right) + \frac{\epsilon^2}{2 \sigma_t^2} \right] .
$$

The prior makes the bracket strictly convex in $\epsilon$, so it has one minimum, $\hat{\epsilon}$. With every corner within the Huber
threshold there, it is the closed form $\hat{\epsilon} = -\dot{r}^\top r / (\dot{r}^\top \dot{r} + \sigma_t^{-2})$ and

$$
E = \tfrac{1}{2} \lVert r \rVert^2 - \frac{(\dot{r}^\top r)^2}{2 \left(\dot{r}^\top \dot{r} + \sigma_t^{-2}\right)} ;
$$

otherwise $\hat{\epsilon}$ is found by Newton steps in one dimension, kept between two bounds that close in on the minimum.

Each corner's Huber weight $w_i$ is taken at $\lVert r_i + \dot{r}_i\,\hat{\epsilon} \rVert$: the residual with the timing error taken
out. A frame that is only late moves every corner along its image velocity by many pixels; weights taken at $r_i$ would treat all of
them as outliers and discount the whole frame, also across the shift, where it is as good as any. With $r$ and $\dot{r}$ the stacked
rows scaled by $\sqrt{w_i}$, marginalizing $\epsilon$ leaves residuals with covariance $I + \sigma_t^2 \dot{r} \dot{r}^\top$, so the
factor whitens its rows by

$$
W = \left(I + \sigma_t^2 \dot{r} \dot{r}^\top\right)^{-1/2} = I - \alpha\,\dot{r} \dot{r}^\top,
\qquad \alpha = \frac{\sigma_t^2}{\rho\,(1 + \rho)}, \quad \rho = \sqrt{1 + \sigma_t^2 \lVert \dot{r} \rVert^2},
$$

a rank-one change to $[A \mid b]$ before its QR compression. Because $\hat{\epsilon}$ is the minimum, the gradient of the linearized
factor equals the gradient of $E$, up to the change of the image velocities with the pose, which is left out.

The frame loses information only along $\dot{r}$: a turning camera keeps what its corners say across the turn, and loses only the
part a timing error could fake. On a turn, a timing error moves the corners by the same number of pixels at any distance, but the
sideways step that explains them grows with the tags' distance.

With estimated tags and timing noise, the frame's corners form one factor with a key for every estimated tag, so one $\epsilon$ is
eliminated from all of them, as the gate takes it: the gate adds $\sigma_t^2\, \dot{\bar{z}} \dot{\bar{z}}^\top$ to $S$, with
$\dot{\bar{z}}$ the predicted corners' image velocities. A factor per tag would give each tag a timing error of its own, which counts
the frame's timing as known several times over and loses that the tags of one frame are seen at one moment. When only the pose is
uncertain, the gate evaluates $d^2$ by the Woodbury identity on the 6×6 $P$ instead of on $S$, and $\dot{\bar{z}}$ is then a seventh
column beside $H$'s six, with variance $\sigma_t^2$.

**In practice:** set `captureTimeStandardDeviationSeconds` to the timestamps' scatter, and to zero when they are exact (see
[cameras](../using/cameras.md#time)). Far tags on a fast turn show the difference first.
