# GTSAMLocalizer

A robot localizer for FRC, built on [GTSAM](https://gtsam.org). It takes the raw AprilTag corners your cameras detect, swerve odometry
and the pose resets robot code already makes, and estimates where the robot is on the field, with its uncertainty. It can
also learn where a field's tags really are, and calibrate the cameras and the wheels.

Robot code uses it through a WPILib vendordep: a Java API over a native library, for the RoboRIO and for simulation and log replay on
Windows.

> [!WARNING]
> **Status: alpha, not yet verified on a robot.** Everything on this site is tested in simulation: a C++ simulator with injected
> errors, PhotonVision's simulation, and the RoboRIO build under emulation. Nothing has been measured on a real robot yet; the
> [real-robot validation](results/real-robot.md) page will report it.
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

| | |
| --- | --- |
| **The corners are the measurement** | Each corner is projected through the camera's full lens model (the 8-coefficient model PhotonVision calibrates) and weighted by its pixel noise, so nothing is tuned per tag count or distance. |
| **The last two seconds, solved together** | Every corner from every camera in the window constrains the poses jointly. A late frame joins the pose at its capture time. |
| **Bad detections are rejected or bounded** | Every frame passes a statistical gate that knows how sure the pose is, and every corner has a robust loss. |
| **Recovers when lost** | Pose solves that agree with each other restart the estimate, then the last seconds are replayed. A robot placed anywhere on the field finds itself once a camera sees two or more tags. |
| **Learns the field and the robot** | Tag poses, camera mounts, lens calibrations, camera clock offsets and the wheel scale can each be estimated, saved and loaded. |
| **Deterministic** | The same inputs give the same outputs, bit for bit, on the same build, so AdvantageKit replay reproduces a match exactly. |

Read on: [What is GTSAM?](understanding/what-is-gtsam.md) and [how the localizer works](understanding/how-it-works.md).

## In simulation

A 90-second drive in PhotonVision's simulation, on a field whose tags are off the official layout by 5.8 cm and 1.4° on average (up to
14 cm and 3.2°), with wheels that read 2% long and slip. Both estimators are given the official layout: GTSAMLocalizer learns the field
as it drives; WPILib's `SwerveDrivePoseEstimator`, fed with PhotonVision's pose solves, cannot. The runs were recorded during
development, before the first release.

| | GTSAMLocalizer | WPILib's estimator |
| --- | --- | --- |
| One tag's pose measured, the others learned while driving | **0.9 cm** RMS position error | 16.8 cm |
| No tag measured: the layout's average pins the learned map | **4.4 cm** | 17.8 cm |

<figure>
<video autoplay loop muted playsinline src="media/comparison-reference-tag.mp4"></video>
<figcaption>The first run, at three times real speed: the true pose in green, GTSAMLocalizer's in blue, WPILib's estimator's in red.</figcaption>
</figure>

Far from the tags, on a field built exactly to its layout, with every camera calibrated and the wheels slipping hard, the robot's two
cameras see only two tags, 6 to 7 m away. With the library's defaults, over two 90-second runs, GTSAMLocalizer's position error was
**4.7 and 4.5 cm** RMS, and that of WPILib's estimator, fed the far pose solves, 17.8 and 17.0 cm. The runs shown change two of
GTSAMLocalizer's noise settings for this scenario: 3.8 and 4.4 cm, against 17.4 and 15.9 cm. Nearer the tags, or with good wheels,
the two are within about a centimeter of each other ([every run](results/simulation.md#far-from-the-tags)).

<figure>
<video autoplay loop muted playsinline src="media/comparison-far-tags.mp4"></video>
<figcaption>Far from the tags, at 1.5 times real speed.</figcaption>
</figure>

<figure>
<video autoplay loop muted playsinline src="media/advantagescope-far-tags.mp4"></video>
<figcaption>The same run in AdvantageScope: GTSAMLocalizer in green, WPILib's estimator in red, a line from the robot to the tag in
each camera's pose solve, and each pose's error now and its RMS so far.</figcaption>
</figure>

Offline, from a 90-second drive and a minute of spinning, the other 31 tags of a 32-tag field are placed to 2.7 mm RMS, and camera
mounts are calibrated to under 1 mm and 0.03°. Each number, with the run it comes from and what simulation does not model, is on the
[simulation results](results/simulation.md) page.

## Get started

1. [Install](getting-started/installation.md) the vendordep.
2. Follow the [quick start](getting-started/quick-start.md), or open one of the [examples](getting-started/examples.md).
3. [Calibrate](calibration/calibrating-a-robot.md) your robot's cameras and wheels with `gtsamcalibrator`, from a log.
