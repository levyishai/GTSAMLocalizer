# GTSAMLocalizer

A robot localizer for FRC, built on [GTSAM](https://gtsam.org). It takes the raw AprilTag corners your cameras detect, swerve odometry
and the pose resets robot code already makes, and estimates where the robot is on the field, with its uncertainty. It can
also learn where a field's tags really are, and calibrate the cameras and the wheels.

Robot code uses it through a WPILib vendordep: a Java API over a native library, for SystemCore and for simulation and log replay on
Windows, Linux and macOS. A separate program can do the [solving on an ARM64 coprocessor](using/coprocessor.md) instead of the robot
controller.

> [!WARNING]
> **Status: alpha, not yet verified on a robot.** Everything on this site is tested in simulation: a C++ simulator with injected
> errors, PhotonVision's simulation, and the SystemCore build on another ARM64 computer. The localizer has not run on a SystemCore or on
> a real robot yet; the
> [real-robot validation](results/real-robot.md) page will report it. Only parts of the odometry were also
> [compared on real matches' logs](using/odometry.md#checked-on-recorded-matches).
>
> **Disclaimer:** This code has huge chunks of code which are AI assisted/generated. While it has been somewhat reviewed, and heavily
> tested in simulations - *USE AT YOUR OWN RISK*. Unfortunately I lack the time and perhaps the skills to do this solely myself. This is
> simply a library I developed for myself and neighboring teams, and saw fit to publish :)

## Why another localizer

The usual approach feeds each camera's own pose solve into a Kalman-style estimator, with standard deviations tuned by hand per tag
count and distance. A pose solve has to get all six degrees of freedom from one frame, so a far or lone tag gives a weak or flipped
pose, which the filter can only trust less. And the solve takes the camera mounts and the tag layout as given: a camera mounted a degree
off, or a field whose tags are a few centimeters off its layout, biases every pose.

GTSAMLocalizer works from the corners themselves, over the last two seconds of the robot's motion:

| Feature | What it does |
| --- | --- |
| **The corners are the measurement** | Each corner is projected through the camera's full lens model (the 8-coefficient model PhotonVision calibrates) and weighted by its pixel noise, so nothing is tuned per tag count or distance. |
| **The last two seconds, solved together** | Every corner from every camera in the window constrains the poses jointly. A late frame joins the pose at its capture time. |
| **Bad detections are rejected or bounded** | Every frame passes a statistical gate that knows how sure the pose is, and every corner has a robust loss. |
| **Recovers when lost** | Pose solves that agree with each other restart the estimate, then the last seconds are replayed. A robot placed anywhere on the field finds itself once a camera sees two or more tags within 5 m. |
| **Learns the field and the robot** | Tag poses, camera mounts, lens calibrations, camera time offsets and the wheel scale can each be estimated, saved and loaded. |
| **Deterministic** | The same inputs give the same outputs, so an AdvantageKit replay [reproduces a match exactly](using/logging-and-replay.md). |

Read on: [What is GTSAM?](understanding/what-is-gtsam.md) and [how the localizer works](understanding/how-it-works.md).

## In simulation

A 90-second drive in PhotonVision's simulation, on a field whose tags are off the official layout by 5.8 cm and 1.4° on average (up to
14 cm and 3.2°), with wheels that read 2% long and slip. Both estimators are given the official layout: GTSAMLocalizer learns the field
as it drives; WPILib's `SwerveDrivePoseEstimator`, fed with PhotonVision's pose solves, cannot.

| | GTSAMLocalizer | WPILib's estimator |
| --- | --- | --- |
| One tag's pose measured, the others learned while driving | **0.9 cm** RMS position error | 16.7 cm |
| No tag measured: the layout's average pins the learned map | **4.6 cm** | 17.6 cm |

<figure>
<video controls autoplay loop muted playsinline src="media/comparison-reference-tag.mp4"></video>
<figcaption>The first run, at three times real speed: the true pose in blue, GTSAMLocalizer's in green, WPILib's estimator's in red.</figcaption>
</figure>

Far from the tags, on a field built exactly to its layout, with every camera calibrated and the wheels slipping hard, the robot's two
cameras see only two tags, 6 to 7 m away. With the library's defaults, over two 90-second runs, GTSAMLocalizer's position error was
**2.1 and 1.9 cm** RMS, and that of WPILib's estimator, fed the far pose solves, 18.2 and 17.8 cm. Nearer the tags, the two were within
about a centimeter of each other ([every run, with its videos](results/simulation.md#far-from-the-tags)).

Offline, from a 90-second drive and a minute of spinning, 31 tags of a 32-tag field (all but the measured one) are placed to 2.7 mm
RMS, and camera mounts are calibrated to under 1 mm and 0.03°. Each number, with the run it comes from and what simulation does not
model, is on the [simulation results](results/simulation.md) page.

## Get started

1. [Install](getting-started/installation.md) the vendordep.
2. Follow the [quick start](getting-started/quick-start.md), or open one of the [examples](getting-started/examples.md).
3. [Calibrate](calibration/calibrating-a-robot.md) your robot's cameras and wheels with `gtsamcalibrator`, from a log.

Questions and bug reports go to the [repository's issues](https://github.com/levyishai/GTSAMLocalizer/issues).
