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
grow when the wheels are probably wrong. It is optional. The module positions and the gyro yaw go in as the drivetrain reports them:
a module's wheel radius, its steering encoder's offset and the gyro's own trim are corrected in the drivetrain's constants, where they
also correct how the robot drives.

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

Each step's rotation comes from the gyro, and its translation from the rigid motion that fits the module displacements best, like
WPILib's swerve odometry. Each step also carries four **quality signals**, which the localizer does not use but `gtsamcalibrator` does:

| Signal | What it is |
| --- | --- |
| Kinematic residual | What the module displacements disagree on after the best rigid motion is fitted to them, in meters. A slipping or skidding wheel raises it. |
| Wheel versus gyro yaw | The yaw change the modules imply next to the gyro's, over the same step. |
| Collision | The gyro's horizontal acceleration spiked, or its pitch or roll passed a bound (a wheel left the floor). The standard deviations are multiplied for a short time after. |
| Gyro jump | The gyro was set (as a pose reset usually does). The step takes its rotation from the wheels instead, so the jump never reaches the localizer as motion. |

Before setting the gyro, call `stepBuilder.expectGyroJump(timestampSeconds)`: a smaller mismatch in the next moment is then taken as the
jump. A large mismatch is a jump whenever it happens.

### Where the steps are built

The steps are built by the native library, in one native call per call of `addSamples`: the same step builder `gtsamcalibrator`
[builds a log's steps again](../calibration/gtsamcalibrator.md#building-the-odometry-steps-again) with. The steps come back to
`addSamples` at once, so robot code, the [smart pose provider](health-and-fallback.md) and the runners use them as before.

When the native library cannot be used, the builder builds the steps in Java instead, so odometry never stops:

```java
stepBuilder.getNativeLibraryProblem().ifPresent(problem -> DriverStation.reportWarning("Odometry steps are built in Java: " + problem, false));
```

It is nothing while the native library builds the steps. A native library that cannot be loaded also keeps a localizer on the robot
from starting (see [troubleshooting](troubleshooting.md#the-localizer-does-not-start)); the
[coprocessor runner](coprocessor.md), which solves elsewhere, is not affected.

Both give the same steps. With the midpoint steering angle off they are the same to the last bit, on every platform: the native
builder takes each rotation's cosine and sine as robot code's `Rotation2d` holds them, and the step's pose and standard deviations
are finished in Java from the chassis motion the native builder fitted. With the midpoint steering angle on they are the same to
rounding, since each takes the half angle's sine and cosine from its own math library: on 6 million steps of real matches, a few
values differed, in their last bit.

### The raw readings

Each step also carries what the sensors read over it, before anything is fitted. The localizer does not use the readings. They are
saved in [batch files](logging-and-replay.md#batch-files) for [`gtsamcalibrator swerve`](../calibration/calibrating-a-robot.md#the-swerve-modules),
which calibrates the modules against each other, so any log a robot has can be used for that.

- The gyro's yaw change. On a gyro jump it holds the jump, which the step's motion does not.
- Every module's readings: the change of its drive distance and its steering angle at the step's start and end, as a list of
  `SwerveModuleReading` in the order of the module locations.

From the readings the offline tools can also build a log's steps again with other settings of the step builder
([`--rebuild-odometry`](../calibration/gtsamcalibrator.md#building-the-odometry-steps-again)), so an option can be tried on a
recorded match before it is turned on in robot code.

They cost batch file size only: 24 bytes per module on each step, so with four modules 96 bytes on a step of 154. At 250 steps a
second that is 1.4 MB a minute, and at 50 steps a second 0.3 MB a minute.

The same tools need the modules' locations, which a batch file carries once, in its config. Set them there and make the step builder
from the same array, so the two cannot differ:

```java
config.swerveModuleLocations = MODULE_LOCATIONS;
GTSAMOdometryStepBuilder stepBuilder = new GTSAMOdometryStepBuilder(config.swerveModuleLocations, odometryStepConfig);
```

### The midpoint steering angle

A module's displacement over a step is the change of its drive distance along a direction. By default that direction is its steering
angle at the step's end, as in WPILib's swerve odometry. While a module steers, that is off by half the steering change: at 250 Hz a
module steering at 180° per second is off by 0.36° on every step, and at 50 Hz by 1.8°.

With `isMidpointSteeringAngleEnabled = true` the displacement is the chord of the arc the module drove: along the steering angle
halfway through the step, and shorter than the driven distance by `sin(change / 2) / (change / 2)`. That is exact for a module that
steers at a steady rate while it drives at a steady speed.

- **When it helps:** while modules steer and drive at once, such as turning while translating, and more at a lower odometry rate. The
  kinematic residual then no longer rises from steering alone.
- **When it does not:** while no module steers, where both rules give the same step. It does not correct a steering encoder that lags
  or leads the drive encoder in time.
- **What changes with it:** the motion, the kinematic residual and the wheels' yaw change of every step in which a module steers.
  Noise values fitted with the option off describe other residuals, so [fit them again](../calibration/calibrating-a-robot.md#the-odometry-noise)
  after turning it on.
- **A steering jump:** a steering angle that changes by more than a quarter turn within one step is not steering, since the reading
  was set anew or flipped by half a turn. That module's displacement is taken along the end angle, as with the option off. A module
  that reverses its drive direction keeps its steering angle while its distance runs backwards, and needs no special case.

It is off by default, so the steps stay exactly as they were.

### The slip rejection

A step's translation is the rigid motion that fits all modules best, so a module that spins or skids pulls it: one of four modules
slipping by 2 cm moves the step by 5 mm. With `moduleSlipRejectionSpeedMetersPerSecond` above zero, a module that disagrees with
the others gets less say.

Given the gyro's yaw change, each module implies the chassis translation on its own. The step's translation becomes the weighted
mean of these, where a module's weight falls with its distance from the others: a half at the setting times the step's duration, a
fifth at twice that. The setting is a speed, so it means the same at any odometry rate. `0.5` is a value to start from: 2 mm on a
4 ms step, 1 cm on a 20 ms step.

- **When it helps:** while one module slips and the others agree, such as one wheel unloaded or on a slick patch. In the example
  above, at a scale of 2 mm, under 0.1 mm of the slip is left in the step.
- **When it does not:** it cannot tell which modules are right. When most of them slip alike, such as three of four spinning by the
  same amount under hard acceleration, it follows them, and the step is farther off than the fit of all modules (the whole slip
  instead of three quarters of it). When two of four slip alike, it stays between the pairs, as the fit does. A slip of about the
  scale is only partly rejected.
- **Choosing the value:** modules disagree a little on every step, from encoder noise and timing. A value near that ordinary
  disagreement takes weight from good modules; a large one does nothing. `getLatestKinematicResidualMeters()` divided by the
  step's duration, while driving without slipping, shows the ordinary disagreement as a speed.
- **What stays as it was:** the step's rotation, its kinematic residual, its wheel yaw change and its standard deviations are still
  those of the fit of all modules. The noise formula so keeps describing a step from the signals it carries, as `gtsamcalibrator`
  recomputes it from a log, and a step in which a module disagreed stays less trusted. A gyro jump's step, and a drive with fewer
  than three modules, keep the fit of all modules. With an off-center module layout the translation also differs slightly from
  the fit's whenever the wheels' yaw change differs from the gyro's, since it takes the gyro's.

It is off by default (`0`), so the steps stay exactly as they were.

### The noise formula

Each step's standard deviations are

- translation: `factor × (floor × √duration + perMeter × length + residualGain × kinematicResidual + mismatchGain × yawMismatch)`
- rotation: `factor × (rotationFloor × √duration + perRadian × |rotation| + gyroJump)`

where `gyroJump` applies only on a gyro jump, and `factor` is the collision factor during a collision and 1 otherwise. The
[floors](../understanding/math.md#the-odometry-noise-model) grow with the square root of the duration, so they add up the same at any
odometry rate.

`OdometryStepConfig` holds the formula's values, the builder's thresholds and its options:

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
| `isMidpointSteeringAngleEnabled` | `false` | Whether a module's displacement is the chord along its [midpoint steering angle](#the-midpoint-steering-angle) instead of the driven distance along its end angle. |
| `moduleSlipRejectionSpeedMetersPerSecond` | 0 (off) | Above zero, a module whose translation is this speed times the step's duration away from the others' gets half the weight in the step's translation: the [slip rejection](#the-slip-rejection). |

The builder checks the config when it is created: the floors and the collision factor must be above zero, and the other values zero or
more. A floor of zero would give a robot at rest a standard deviation of zero.

The defaults are starting values for a typical swerve drive. `gtsamcalibrator odometry --fit-noise` fits the formula to your robot from
logs and prints the values as Java lines to paste; see [calibrating a robot](../calibration/calibrating-a-robot.md#the-odometry-noise).

## The wheel scale

A wheel whose real radius differs from the configured one makes every distance a little off, the same way every time. Set
`config.odometryScale` to the ratio of the real distance to the reported one, or better, fix the wheel radius in the drivetrain's
constants. `gtsamcalibrator odometry` measures the scale from turning in place; see
[calibrating a robot](../calibration/calibrating-a-robot.md#the-wheel-scale).

Corrections of a single module, its wheel radius or its steering encoder's offset, belong in the drivetrain's constants, where they
also correct how the robot drives; the library has no setting for them. `gtsamcalibrator swerve` measures them from the
[raw readings](#the-raw-readings); see [calibrating a robot](../calibration/calibrating-a-robot.md#the-swerve-modules).
