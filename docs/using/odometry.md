# Odometry

Odometry is what holds the pose between camera frames, and what carries a correction from a frame's capture time to now. The localizer
takes it as `OdometryStep`s: how the robot moved, in its own frame, between two times.

## Odometry steps

```java
OdometryStep step = new OdometryStep(startTimeSeconds, endTimeSeconds, motion, standardDeviations);
```

- `motion` is a `Transform3d` from the robot's pose at the start to its pose at the end, in the robot's frame at the start: x forward,
  y left. The difference between two consecutive odometry poses works: `new Transform3d(previousPose, currentPose)`, with `Pose3d`s
  (`new Pose3d(pose2d)` makes one from a drivetrain's `Pose2d`).
- `standardDeviations` is a `PoseStandardDeviations` (x, y, z, roll, pitch, yaw) for the step's motion, and all six values must be
  above zero: a step with a value that is not is dropped and counted. The floor factor holds every pose's z, roll and pitch, so their
  values matter little; the step builder gives them the translation's and the rotation's.
- Each step starts where the previous one ended. A small gap is bridged (see `maximumOdometryGapSeconds` in the
  [configuration reference](configuration.md#odometry)); a step that overlaps the previous one is dropped and counted.

Steps can come at any rate. The localizer composes them between its 50 Hz grid poses, so a 250 Hz odometry thread gives a more exact
motion at each frame's capture time than a 50 Hz loop.

Any code can make steps. The standard deviations matter: they decide how much the localizer trusts the wheels against the cameras.
Too small, and the cameras cannot correct a slip; too large, and the pose jitters between frames.

## The step builder

For swerve drives, `GTSAMOdometryStepBuilder` makes the steps from the module positions and the gyro, with standard deviations that
grow when the wheels are probably wrong. It is optional.

```java
OdometryStepConfig odometryStepConfig = new OdometryStepConfig();      // the defaults, or values fitted by gtsamcalibrator
GTSAMOdometryStepBuilder stepBuilder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, odometryStepConfig);

// For each batch of odometry samples (from an odometry thread, or once a loop):
List<OdometryStep> steps = stepBuilder.addSamples(
        modulePositions,       // SwerveModulePosition[sample][module]
        gyroYaws,              // Rotation2d[sample]
        timestampsSeconds,     // double[sample], FPGA time
        pitchDegrees,          // double[sample], or an empty array
        rollDegrees,           // double[sample], or an empty array
        horizontalAccelerationsG);  // double[sample], or an empty array
```

It builds a step between each pair of consecutive samples, including the last sample of the previous call. It copies the samples, so
robot code may reuse its arrays. A sample whose time is not a number, or does not move forward, is skipped. It is not thread-safe:
call it from one thread, such as the odometry thread, and hand the steps to the main loop through a thread-safe queue.

Each step's rotation comes from the gyro, like WPILib's swerve odometry. Each step also carries four **quality signals**, which the
localizer does not use but `gtsamcalibrator` does:

| Signal | What it is |
| --- | --- |
| Kinematic residual | What the module displacements disagree on after the best rigid motion is fitted to them, in meters. A slipping or skidding wheel raises it. |
| Wheel versus gyro yaw | The yaw change the modules imply next to the gyro's, over the same step. |
| Collision | The gyro's horizontal acceleration spiked, or its pitch or roll passed a bound (a wheel left the floor). The standard deviations are multiplied for a short time after. |
| Gyro jump | The gyro was set (as a pose reset usually does). The step takes its rotation from the wheels instead, so the jump never reaches the localizer as motion. |

Before setting the gyro, call `stepBuilder.expectGyroJump(timestampSeconds)`: a smaller mismatch in the next moment is then taken as the
jump. A large mismatch is a jump whenever it happens.

### The noise formula

Each step's standard deviations are

- translation: `factor × (floor × √duration + perMeter × length + residualGain × kinematicResidual + mismatchGain × yawMismatch)`
- rotation: `factor × (rotationFloor × √duration + perRadian × |rotation| + gyroJump)`

where `gyroJump` applies only on a gyro jump, and `factor` is the collision factor during a collision and 1 otherwise. The
[floors](../understanding/math.md#the-odometry-noise-model) grow with the square root of the duration, so they add up the same at any
odometry rate.

`OdometryStepConfig` holds the formula's values and the builder's thresholds:

| Field | Default | What it does |
| --- | --- | --- |
| `translationStandardDeviationFloorMetersPerSquareRootSecond` | 0.003 | The translation noise of a step that does not move. |
| `translationStandardDeviationPerMeter` | 0.02 | The translation noise per meter moved. |
| `kinematicResidualGain` | 1 | How much of the kinematic residual is added. |
| `yawMismatchGainMetersPerRadian` | 0.1 | How much the wheel versus gyro mismatch adds. |
| `rotationStandardDeviationFloorRadiansPerSquareRootSecond` | 0.0015 | The rotation noise of a step that does not turn. |
| `rotationStandardDeviationPerRadian` | 0.01 | The rotation noise per radian turned. |
| `gyroJumpRotationStandardDeviationRadians` | 0.035 (2°) | Added to a gyro jump's step, which takes its rotation from the wheels. |
| `collisionStandardDeviationFactor` | 10 | What the standard deviations are multiplied by during a collision. |
| `unexpectedGyroJumpThresholdRadians` | 0.5 | A wheel versus gyro mismatch beyond this is a gyro jump at any time. |
| `expectedGyroJumpThresholdRadians` | 0.052 (3°) | Within the window after `expectGyroJump`, a mismatch beyond this is a gyro jump. |
| `expectedGyroJumpWindowSeconds` | 0.25 | How long that window lasts after `expectGyroJump`. |
| `collisionHorizontalAccelerationThresholdG` | 2 | A horizontal acceleration beyond this, in g, is a collision. |
| `collisionTiltThresholdDegrees` | 5 | A pitch or roll beyond this, in degrees, is a collision. |
| `collisionHoldSeconds` | 0.25 | How long after a collision its steps keep the collision factor. |

The builder checks the config when it is created: the floors and the collision factor must be above zero, and the other values zero or
more. A floor of zero would give a robot at rest a standard deviation of zero.

The defaults are starting values for a typical swerve drive. `gtsamcalibrator odometry --fit-noise` fits the formula to your robot from
logs and prints the values as Java lines to paste; see [calibrating a robot](../calibration/calibrating-a-robot.md#the-odometry-noise).

## The wheel scale

A wheel whose real radius differs from the configured one makes every distance a little off, the same way every time. Set
`config.odometryScale` to the ratio of the real distance to the reported one, or better, fix the wheel radius in the drivetrain's
constants. `gtsamcalibrator odometry` measures the scale from turning in place; see
[calibrating a robot](../calibration/calibrating-a-robot.md#the-wheel-scale).
