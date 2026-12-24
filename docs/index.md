# GTSAMLocalizer

A robot localizer for FRC, built on [GTSAM](https://gtsam.org). It takes the raw AprilTag corners your cameras detect, swerve odometry
and the pose resets robot code already makes, and estimates where the robot is on the field, with an uncertainty you can trust. It can
also learn where a field's tags really are, and calibrate the cameras and the wheels.

Robot code uses it through a WPILib vendordep: a Java API over a native library, for the RoboRIO and for simulation and log replay on
Windows.

!!! warning "Status: alpha, not yet verified on a robot"
    Everything on this site is tested in simulation: a C++ simulator with injected errors, PhotonVision's simulation, and the RoboRIO
    build under emulation. Nothing has been measured on a real robot yet; the [real-robot validation](results/real-robot.md) page will
    report it.

## Why another localizer

The usual approach feeds each camera's own pose solve into a Kalman-style estimator, with standard deviations tuned by hand per tag
and per distance. A pose solve has already thrown information away, and the filter fights you: tags near the edge of the image are
biased by lens distortion, a frame that arrives late is applied at the wrong time, one flipped detection drags the pose, and a field
whose tags are a few centimeters off its layout cannot be fixed by any tuning.

GTSAMLocalizer works from the corners themselves, over the last two seconds of the robot's motion:

| | |
| --- | --- |
| **Raw corners, the lens inside** | Each corner is projected through the camera's full lens model (the 8-coefficient model PhotonVision calibrates), so a tag at the edge of the image counts as much as one in the middle. No per-tag tuning. |
| **Late frames correct the past** | A frame attaches to the robot's pose at its own capture time, and the correction carries forward to now. |
| **Bad detections cannot drag the pose** | Every frame passes a statistical gate that knows how sure the pose is, and every corner has a robust loss. |
| **Recovers when lost** | Pose solves that agree with each other restart the estimate, then the last seconds are replayed. A robot placed anywhere on the field finds itself. |
| **Learns the field and the robot** | Tag poses, camera mounts, lens calibrations, camera clock offsets and the wheel scale can each be estimated, saved and loaded. |
| **Deterministic** | The same inputs give the same outputs, bit for bit, so AdvantageKit replay reproduces a match exactly. |

[What is GTSAM?](understanding/what-is-gtsam.md){ .md-button } [How the localizer works](understanding/how-it-works.md){ .md-button }

## In simulation

A 90-second drive in PhotonVision's simulation, on a field whose tags are about 4 cm and 1.5° off the official layout, with wheels that
read 2% long and slip. Both estimators are given the official layout; the comparison is WPILib's `SwerveDrivePoseEstimator` fed with
PhotonVision's pose solves.

| | GTSAMLocalizer | WPILib's estimator |
| --- | --- | --- |
| One tag's pose measured, the others learned while driving | **0.9 cm** RMS position error | 16.8 cm |
| No tag measured: the layout's average pins the learned map | **4.4 cm** | 17.8 cm |

<figure>
<video autoplay loop muted playsinline src="media/comparison-reference-tag.mp4"></video>
<figcaption>The first run, at three times real speed: the true pose in green, GTSAMLocalizer's in blue, WPILib's estimator's in red.</figcaption>
</figure>

The tags of a 32-tag field are learned to 2.7 mm RMS from a 90-second drive and a minute of spinning, and camera mounts are calibrated
to under 1 mm and 0.03°. Each number, with the run it comes from and what simulation does not model, is on the
[simulation results](results/simulation.md) page.

## Get started

1. [Install](getting-started/installation.md) the vendordep.
2. Follow the [quick start](getting-started/quick-start.md), or open one of the [examples](getting-started/examples.md).
3. [Calibrate](calibration/calibrating-a-robot.md) your robot's cameras and wheels with `gtsamcalibrator`, from a log.
