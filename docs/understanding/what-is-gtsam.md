# What is GTSAM?

[GTSAM](https://gtsam.org) (Georgia Tech Smoothing and Mapping) is an open-source C++ library for estimation with factor graphs, used
widely in robotics research and industry for localization, mapping and calibration. GTSAMLocalizer states the FRC localization problem
as a factor graph and solves it incrementally with GTSAM's iSAM2, over a fixed window. Using the library does not require knowing
GTSAM; this page explains the formulation, because it determines how the localizer behaves.

## Why not a Kalman filter on pose solves

The common FRC pipeline has each camera solve a whole robot pose from every frame (a PnP solve on the tag corners, through the camera's
calibrated lens model), and a Kalman-style estimator, such as WPILib's `SwerveDrivePoseEstimator`, fuses those poses with the odometry,
each at its capture time, weighted by standard deviations set by hand per tag count and distance. GTSAMLocalizer replaces both steps:

**A frame corrects the estimate; it never has to produce a pose.** The localizer compares the corners a camera saw with where the
current estimate puts them, and corrects the estimate by what those pixels show, mostly the direction to the tag. The odometry, the
floor, the other cameras and the earlier frames supply the rest, so even a distant or lone tag helps. A pose solve, by contrast, has to
recover all six degrees of freedom from one frame, often from a single tag a few meters away, where a small turn and a small sideways
shift look almost the same and the tag can fit two different poses; the filter can only trust such a solve less, through standard
deviations set by hand. Here each corner is weighted by its pixel noise, and a far tag already counts less, so nothing is tuned per tag
count or distance.

**The last two seconds are solved together.** Every corner in the window constrains the poses jointly, through the odometry between
them: a tag seen from two places as the robot moves, or tags seen by two cameras, pin down what each frame alone leaves loose. Separate
pose solves lose that, since each passes on only its pose. A late frame joins the pose at its capture time and is weighed with
everything else in the window, rather than applied once as a correction carried forward.

**Mounts, lenses and tag positions can be estimated from the data.** Each can be an unknown like the pose itself:
[`gtsamcalibrator`](../calibration/calibrating-a-robot.md) estimates them from a log and checks each result on data it was not fitted
on, and the localizer can [estimate them while it runs](../using/learning.md). The usual pipeline takes them as given, yet camera
mounts, lens calibrations, camera clocks, tag positions and the wheel scale come from a tape measure, CAD and the field drawings, and
are often a centimeter or a degree off, which biases every pose whatever the tuning. Each is held at its configured value unless set to
be estimated, and is measured only as well as the driving shows it (a mount needs views from several distances and angles, a clock
offset needs the robot turning); one held at a wrong value still biases the result.

**Bad frames are caught against the estimate.** Each frame is compared with the corners the estimate predicts, allowing for how sure
the estimate is. Frames that disagree more than chance allows are rejected, and a robust loss limits how hard the rest can pull.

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
