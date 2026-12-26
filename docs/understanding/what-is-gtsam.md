# What is GTSAM?

[GTSAM](https://gtsam.org) (Georgia Tech Smoothing and Mapping) is an open-source C++ library for estimation with factor graphs, used
widely in robotics research and industry for localization, mapping and calibration. GTSAMLocalizer states the FRC localization problem
as a factor graph and solves it with GTSAM's incremental smoother. Using the library does not require knowing GTSAM; this page explains
the formulation, because it determines how the localizer behaves.

## Why not a Kalman filter on pose solves

The common FRC pipeline has each camera solve a whole robot pose from every frame (a PnP solve on the tag corners), and a Kalman-style
estimator, such as WPILib's `SwerveDrivePoseEstimator`, blends those poses into the odometry, with standard deviations tuned by hand by
tag count and distance. GTSAMLocalizer works differently:

**A frame refines the pose; it never has to produce one.** A pose solve has to recover all six degrees of freedom from one frame, often
from the four corners of a single tag a few meters away. That is fragile: depth is hard to judge, a small turn and a small sideways
shift look almost the same, and a single tag can fit two different poses. The localizer never asks a frame for a pose. It compares the
corners a camera saw with where the current estimate says they should be, and corrects the estimate by what those pixels actually
show, mostly the direction to the tag. The odometry, the floor, the other cameras and the earlier frames supply the rest, so even a
distant tag helps, and there are no standard deviations to tune by tag count or distance.

**Mounts, lenses and tag positions are learned, not assumed.** Camera mounts, lens calibrations, camera clocks, tag positions and the
wheel scale come from a tape measure, CAD and the field drawings, and are often a centimeter or a degree off. A filter takes them as
given, so each such error becomes a bias in every pose of every match. Here they can be unknowns like the pose itself: the localizer
estimates them while it runs, and [`gtsamcalibrator`](../calibration/calibrating-a-robot.md) estimates them from logs and checks each
result on data it was not fitted on. A quantity is learned only as well as the driving shows it: a mount needs views from several
distances and angles, a clock offset needs the robot turning.

**Late frames count at the moment they were taken.** A frame arrives 30 to 100 ms after its capture. It is attached to the pose at its
capture time, and its correction carries forward through the odometry to the present.

**The lens is modeled at each corner.** The full distortion model PhotonVision calibrates is applied to every detected corner, so corners
near the edge of a wide-angle image get the weight they deserve, instead of distorting a pose solve.

**Bad frames are caught against the estimate.** Each frame is compared with the corners the estimate predicts, allowing for how sure
the estimate is. Frames that disagree more than chance allows are rejected, and a robust loss limits how hard the rest can pull.

## The formulation

**The unknowns** are the robot's pose every 20 ms over the last two seconds and, when configured to be estimated, each tag's pose, each
camera's mount, lens calibration and clock offset, and the wheel scale.

**The factors** are the measurements and constraints, each a function of a few unknowns with its own noise model:

- an odometry step between consecutive poses, with its standard deviations;
- one reprojection factor per detected corner: the corner's pixel, predicted from the robot's pose, the camera's mount, its lens model
  and the tag's pose, against the detected pixel;
- a floor factor on every pose, holding its height, roll and pitch near zero;
- a pose reset, when robot code makes one, and a prior on each estimated quantity, around its configured value.

![A factor graph: the robot's poses in a row joined by odometry, camera frames joining poses to tags](../assets/diagrams/factor-graph.svg)

*The robot's recent poses, joined by odometry, and camera frames that join poses to the tags they saw.*

The estimate is the assignment of the unknowns that minimizes the sum of squared errors over all factors, each weighted by its inverse
covariance: under Gaussian noise, the most probable one given every measurement. A useful mental model is a network of springs, one per
factor, stiff where the measurement is precise; the estimate is where the network comes to rest. Two properties follow:

- **The uncertainty comes with the estimate.** The curvature of the cost at the solution gives the covariance of every unknown; the
  localizer reports the current pose's with every result.
- **Every unknown is solved jointly.** A camera mounted a degree off makes all of its frames disagree in a consistent direction, and
  when the mount is an unknown, the solution moves it until they agree. This is how the library learns a field and calibrates cameras
  from ordinary driving.

## Smoothing over a window

A filter keeps only the current state: once a measurement is applied, it cannot be revisited, and errors in its linearization stay.
A **fixed-lag smoother** keeps the last two seconds of poses as unknowns and re-solves them as measurements arrive, relinearizing where
the estimate has moved. Older information is not discarded: when a pose leaves the window, GTSAM summarizes everything it carried as a
Gaussian prior on the variables that remain (marginalization), so the cost per loop stays bounded however long the robot runs.

## Fast enough for a robot loop

GTSAM's incremental solver, [iSAM2](https://www.cs.cmu.edu/~kaess/pub/Kaess12ijrr.pdf), keeps the factorization of the problem between
loops and updates only the part the new factors affect. With the tags fixed, a loop takes about 0.2 ms on a laptop; see
[performance](../results/performance.md).

## Further reading

- [How the localizer works](how-it-works.md): one loop, step by step.
- [The math behind it](math.md): the models and the equations.
- F. Dellaert and M. Kaess, [*Factor Graphs for Robot Perception*](https://www.cs.cmu.edu/~kaess/pub/Dellaert17fnt.pdf), 2017: the
  standard introduction, by GTSAM's authors.
- [gtsam.org](https://gtsam.org): tutorials and the library's documentation.
