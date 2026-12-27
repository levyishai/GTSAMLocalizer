# What is GTSAM?

[GTSAM](https://gtsam.org) (Georgia Tech Smoothing and Mapping) is an open-source C++ library for estimation with factor graphs, used
widely in robotics research and industry for localization, mapping and calibration. GTSAMLocalizer states the FRC localization problem
as a factor graph and solves it incrementally with GTSAM's iSAM2, over a fixed window. Using the library does not require knowing
GTSAM; this page explains the formulation, because it determines how the localizer behaves.

## Why not a Kalman filter on pose solves

The common FRC pipeline has each camera solve its own 6-DOF robot pose from every frame (a PnP solve on the tag corners, single-tag or
multi-tag), and a Kalman-style estimator, such as WPILib's `SwerveDrivePoseEstimator`, fuses those poses with odometry, with standard
deviations tuned by hand by tag count and distance. GTSAMLocalizer differs from it in two main ways.

**1. A frame constrains the pose; it does not have to determine it.** A PnP solve must recover all six degrees of freedom from one
frame, often from the four corners of a single tag a few meters away, a few dozen pixels across. That problem is poorly conditioned:
depth is weakly determined, a small rotation and a small translation explain nearly the same pixels, and a single tag has two plausible
solutions. The resulting pose error is neither Gaussian nor independent from frame to frame, which is what a filter assumes of its
measurements. GTSAMLocalizer never solves a pose from a frame to track the robot. Each detected corner is a reprojection factor on a robot pose that is
already constrained by the odometry, by the floor (its height, roll and pitch), by the other cameras and by the frames before it. A
distant tag contributes what its pixels actually determine, mostly direction, and the directions it cannot determine are supplied by
the rest of the problem.

**Bottom line:** every tag detection, near or far, refines a pose that the rest of the data already constrains, instead of becoming a
pose of its own with its own errors. Each measurement makes the estimate more accurate, and there are no standard deviations to tune
by tag count or distance.

**2. Hand-measured quantities can be estimated instead of assumed.** Camera mounts, lens calibrations, camera clock offsets, tag poses
and the wheel scale come from a tape measure, CAD and the field drawings, and are commonly a centimeter or a degree off. A filter takes
them as given, so an error in any of them becomes a bias that no tuning of its noise removes. In a factor graph they are further
unknowns, constrained by the same measurements: the localizer can estimate them while it runs, and
[`gtsamcalibrator`](../calibration/calibrating-a-robot.md) estimates them from logs and checks each result on data it was not fitted on.
This has limits: a quantity is estimated only as well as the data observes it (a mount needs views from several distances and angles, a
time offset needs the robot turning), and a quantity held fixed at a wrong value still biases the result.

**Bottom line:** a mount or a tag that is a centimeter or a degree off is found and corrected from a log, once, instead of being an
error in every pose of every match.

The remaining differences follow from the same formulation:

- **Late frames are applied at their capture time.** A frame arrives 30 to 100 ms after it was captured; it attaches to the pose at its
  capture time, and the correction propagates through the odometry to the present.
- **The lens model is applied to the corners themselves.** The full 8-coefficient distortion model PhotonVision calibrates is part of
  each reprojection factor, so corners near the edge of a wide image are weighted correctly rather than through a pose solve's
  distorted error.
- **Outliers are tested against the current estimate.** A frame is compared with the corners the estimate predicts, accounting for the
  estimate's own uncertainty; frames that disagree beyond chance are rejected, and a robust loss bounds the influence of the rest.

## The formulation

**The unknowns** are the robot's pose every 20 ms over the last two seconds and, when configured to be estimated, each tag's pose, each
camera's mount, lens calibration and time offset, and the wheel scale.

**The factors** are the measurements and constraints, each a function of a few unknowns with its own noise model:

- an odometry step between consecutive poses, with its standard deviations;
- a reprojection residual for each detected corner: the corner's pixel, predicted from the robot's pose, the camera's mount, its lens
  model and the tag's pose, against the detected pixel;
- a floor factor on every pose, holding its height, roll and pitch near zero;
- a pose reset, when robot code makes one, and a prior on each estimated quantity, around its configured value.

![A factor graph: the robot's poses in a row joined by odometry, camera frames joining poses to tags](../assets/diagrams/factor-graph.svg)

*The robot's recent poses, joined by odometry, and camera frames that join poses to the tags they saw.*

The estimate is the assignment of the unknowns that minimizes the sum of squared errors over all factors, each weighted by its inverse
covariance: under Gaussian noise, the most probable one given every measurement. Picture a network of springs, one per factor, stiff
where the measurement is precise; the estimate is where the network comes to rest. Two properties follow:

- **The uncertainty comes with the estimate.** The curvature of the cost at the solution gives the covariance of every unknown; the
  localizer reports the current pose's with every result.
- **Every unknown is solved jointly.** A camera mounted a degree off makes all of its frames disagree in a consistent direction, and
  when the mount is an unknown, the solution moves it until they agree. This is how the library learns a field and calibrates cameras
  from ordinary driving.

## Smoothing over a window

A filter keeps only the current state: once a measurement is applied, it cannot be revisited, and errors in its linearization stay.
A **fixed-lag smoother** keeps the last two seconds of poses as unknowns and re-solves them as measurements arrive, relinearizing where
the estimate has moved. Older information is not discarded: when a pose leaves the window, everything it carried is summarized as a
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
