# Odometry

Odometry is what holds the pose between camera frames, and what carries a correction from a frame's capture time to now. The localizer
takes it as `OdometryStep`s: how the robot moved, in its own frame, between two times.

For a swerve drive, the usual setup is the [step builder](#the-step-builder) with its defaults, and one [check of the gyro's
signs](#ramps-and-bumps). The rest of this page explains the defaults, which most teams never change:
how much each step is trusted (the [noise formula](#the-noise-formula)), the [wheel scale](#the-wheel-scale), and the builder's
[options](#the-builders-options). Every value is in [the settings](#the-settings) at the end.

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
Too small, and the cameras cannot correct a slip; too large, and the pose jitters between frames. The step builder's
[noise formula](#the-noise-formula) is a place to start for any drivetrain:
`OdometryStepConfig.calculateTranslationStandardDeviationMeters` and `calculateRotationStandardDeviationRadians` give a step's values.

## The step builder

For swerve drives, `GTSAMOdometryStepBuilder` makes the steps from the module positions and the gyro, with standard deviations that
grow when the wheels are probably wrong. It is optional. The module positions and the gyro yaw go in as the drivetrain reports them:
a module's wheel radius, its steering encoder's offset and the gyro's own trim are corrected in the drivetrain's constants, where they
also correct how the robot drives.

```java
GTSAMOdometryStepBuilder stepBuilder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS);

// For each batch of odometry samples (from an odometry thread, or once a loop):
List<OdometryStep> steps = stepBuilder.addSamples(
        modulePositions,       // SwerveModulePosition[sample][module]
        gyroYaws,              // Rotation2d[sample]
        timestampsSeconds,     // double[sample], FPGA time
        pitchDegrees,          // double[sample], positive with the nose down, or an empty array
        rollDegrees,           // double[sample], positive leaning to the right, or an empty array
        horizontalAccelerationsG);  // double[sample], or an empty array
```

It builds a step between each pair of consecutive samples, including the last sample of the previous call. It copies the samples, so
robot code may reuse its arrays. It is not thread-safe: call it from one thread, such as the odometry thread, and hand the steps to
the main loop through a thread-safe queue.

A sample is skipped, and the next step spans it, when:

- its time is not finite, or is not after the time of the sample before it;
- a wheel position or the gyro's rotation is missing or not finite;
- it does not hold one position per module.

`getDroppedSampleCount()` counts the skipped samples. A skipped sample does not extend the collision hold either. When the arrays
of wheel positions, gyro rotations and timestamps differ in length, the samples beyond the shortest are not read, and not counted.
Nothing else leaves a sample out: a gyro jump, a collision and the [slip rejection](#the-slip-rejection) change how a step is
built, and every valid sample still ends one.

Each step's rotation comes from the gyro, and its translation from the rigid motion that fits the module displacements best, like
WPILib's swerve odometry, corrected for the [wheels' grip](#the-wheels-grip). Each step also carries four **quality signals**, which the localizer does not use but `gtsamcalibrator` does:

| Signal | What it is |
| --- | --- |
| Kinematic residual | What the module displacements disagree on after the best rigid motion is fitted to them, in meters. A slipping or skidding wheel raises it. |
| Wheel versus gyro yaw | The yaw change the modules imply next to the gyro's, over the same step. |
| Collision | The gyro's horizontal acceleration spiked, or its pitch or roll passed a bound (a wheel left the floor). The standard deviations are multiplied for a short time after. |
| Gyro jump | The gyro was set (as a pose reset usually does). The step takes its rotation from the wheels instead, so the jump never reaches the localizer as motion. |

Before setting the gyro, call `stepBuilder.expectGyroJump(timestampSeconds)`: for the next quarter of a second, a mismatch above half a
degree in one step is then taken as the jump. Without the call only a large mismatch is, so a gyro moved by a few degrees reaches the
localizer as a real turn, and its heading is off by that much until tags correct it. Robot code that never sets the gyro, and keeps the
heading as an offset instead, does not need it.

## Ramps and bumps

On a ramp the robot's cameras tilt with it, by 15° on a steep one, and a robot that is pushed or brakes hard leans by a few degrees on a
flat floor too. Taken as level, what the cameras see then does not fit the robot's pose: the
frames are rejected, or move the pose, while the wheels slip the most. So the cameras tilt with the robot, by the roll and pitch the gyro
read at each frame's capture time. This is on by default, and needs one check: with a sign wrong or the two swapped, it is worse than
without.

**Check the signs once.** Watch the gyro's pitch and roll, in Phoenix Tuner X for a Pigeon 2, with the robot on a flat floor:

1. At rest, both read within about half a degree of zero, facing in any direction.
2. Lift the robot's nose: the pitch must go **negative**.
3. Lift its left side: the roll must go **positive**.

- **What it needs:** the gyro's pitch and roll in every call of the step builder, as in the example above. A step made without the
  builder takes them as its last two values, in radians. A step without them counts as level.
- **If the signs are wrong:** they are WPILib's, and a Pigeon 2 reports them this way once its mount pose is set. For a gyro that does
  not, turn the values around before passing them.
- **If it does not read zero at rest:** it is mounted at an angle its settings do not know. Run the mount calibration in Phoenix Tuner X for
  a Pigeon 2.
- **Turning it off:** `config.advanced.gyroTilt.isEnabled = false`, for a gyro that gives no usable pitch and roll. Passing none has nearly the same
  effect.
- **The pose stays on the floor:** `fieldToRobot` is still where the robot is on the flat field. Its height, roll and pitch are what is
  left over, usually a few centimeters and a degree or less. They are not the robot's tilt or its height on a ramp: without a new frame
  the height returns to zero within about a tenth of a second.
- **The distance on a ramp:** the wheels measure along the ramp, which at 15° is 3.4% longer than the floor under it. The localizer does
  not correct that, and the tags do: on a ramp of half a meter it is under 2 cm.
- **What else changes:** the pose is held to the floor less tightly, on flat floor too, so that the robot's height on a ramp, or a gyro
  that is a little off, does not push the position. `heightStandardDeviationMeters` and `tiltStandardDeviationRadians` in the
  [configuration reference](configuration.md#the-gyros-tilt) say how much.
- **Calibrating and learning leave it out:** a camera tilted by a degree looks the same as a robot that leans by a degree, so while a camera's
  mount or a tag is estimated, the robot is taken as standing level on a flat floor, whatever the setting. Learn on flat floor, and not over
  bumps. `gtsamcalibrator` leaves out the moments in which the robot leans; see
  [a robot that leans](../calibration/gtsamcalibrator.md#a-robot-that-leans).
- **Do not tilt the cameras twice:** a camera whose pose robot code sends with every frame must send it relative to the robot, without
  the robot's own tilt.

Every step carries the gyro's roll and pitch, also with the setting off, so a batch file can be solved again with and without it: give
`gtsamcalibrator benchmark` a `--priors` file with `{"advanced": {"gyroTilt": {"isEnabled": false}}}`.

A steep ramp also passes the step builder's `collisionTiltThresholdDegrees`, so the wheels are trusted less while the robot is on it.

## The noise formula

Errors that are random from one moment to the next partly cancel each other. After 4 m the odometry is typically off by twice as much
as after 1 m, not by four times as much. What adds up in a straight line is the square of the standard deviation, the *variance*, so the
formula adds variances:

- translation variance: `floor² × duration + perSquareRootMeter² × length + residualGain² × residualSpeed² × duration +
  mismatchGain² × mismatchSpeed² × duration`
- rotation variance: `rotationFloor² × duration + perSquareRootRadian² × |rotation| + gyroJump²`

and each standard deviation is `factor × √variance`. `factor` is the collision factor during a collision and 1 otherwise, and `gyroJump`
applies only on a gyro jump. Each term covers one way in which wheels go wrong:

- **The floors:** a little uncertainty for every second, also at rest.
- **The length and the rotation:** scrub and small bumps, for every meter driven and every radian turned.
- **The residual speed:** the kinematic residual divided by the step's duration, in meters per second: how fast the wheels disagree with
  each other. A slip twice as fast gives twice the standard deviation, and one that lasts four times as long gives twice as well.
- **The mismatch speed:** the same for the wheel versus gyro yaw mismatch, in radians per second.

For example, with the defaults, one second at 2 m/s without a slip gives `√(0.003² × 1 + 0.1² × 2)`, 141 mm. With the wheels
disagreeing at 0.3 m/s for that second, `0.1² × 0.3² × 1` is added to the variance: 145 mm.

**The odometry rate hardly matters.** A second of driving cut into 50 steps or into 250 gives the same sum, so one set of values holds
for a 50 Hz loop and for a 250 Hz odometry thread. Only the signals themselves differ a little between rates, since the residual and
the mismatch of a short step hold more of the sensors' own noise: on [recorded matches](#checked-on-recorded-matches) thinned from
250 Hz to 100 and 50 Hz, values fitted at 250 Hz gave a standard deviation up to 20% smaller at 50 Hz. A step shorter than 1 ms counts
as 1 ms in the two speeds, so two samples with almost the same time are not taken for a very fast slip.

### The default values

Most teams never change them: a swerve drive on carpet does not need values of its own. They go in an `OdometryStepConfig`, the step
builder's optional second argument. `gtsamcalibrator odometry --fit-noise` fits the formula to a robot from its logs, for someone who
wants to look closer; see [calibrating a robot](../calibration/calibrating-a-robot.md#the-odometry-noise).

The noise per meter is far larger than the random errors of a good drive. The formula takes the steps' errors as independent, and a slip's
are not: it lasts many steps and pushes all of them the same way, and part of it raises no signal at all, as when all wheels slip
alike. A value that covers only the random part makes the localizer follow the wheels too far wherever the tags are weak. A
robot that only drives calmly, in practice or in a simulation, gets a steadier pose from a smaller value, such as 0.02.

## The wheel scale

A wheel whose real radius differs from the configured one makes every distance a little off, the same way every time. Set
`config.odometryScale` to the ratio of the real distance to the reported one, or better, fix the wheel radius in the drivetrain's
constants. `gtsamcalibrator odometry` measures the scale from turning in place; see
[calibrating a robot](../calibration/calibrating-a-robot.md#the-wheel-scale).

With `config.odometryScale` set, create [`GTSAMSmartPoseProvider`](health-and-fallback.md#the-pose-now) with the same scale, so it brings
the pose forward as the localizer does.

Corrections of a single module, its wheel radius or its steering encoder's offset, belong in the drivetrain's constants, where they
also correct how the robot drives; the library has no setting for them. `gtsamcalibrator swerve` measures them from the
[raw readings](#the-raw-readings); see [calibrating a robot](../calibration/calibrating-a-robot.md#the-swerve-modules).

## The builder's options

Four options change how a step is built or what it carries. The defaults suit most robots.

### The midpoint steering angle

A module's displacement over a step is the change of its drive distance along a direction. WPILib's swerve odometry takes the steering
angle at the step's end. While a module steers, that is off by half the steering change: at 250 Hz a module steering at 180° per second
is off by 0.36° on every step, and at 50 Hz by 1.8°.

The step builder takes the chord of the arc the module drove: along the steering angle halfway through the step, and shorter than the
driven distance by `sin(change / 2) / (change / 2)`. That is exact for a module that steers at a steady rate while it drives at a steady
speed.

- **When it helps:** while modules steer and drive at once, such as turning while translating, and more at a lower odometry rate. The
  kinematic residual then no longer rises from steering alone.
- **When it does not:** while no module steers, where both rules give the same step. It does not correct a steering encoder that lags
  or leads the drive encoder in time.
- **What it does on real matches:** the gain is small and steady ([the comparison](#checked-on-recorded-matches)).
- **What it affects:** the motion, the kinematic residual and the wheels' yaw change of every step in which a module steers. Noise
  values fitted with the option off describe other residuals, so [fit them
  again](../calibration/calibrating-a-robot.md#the-odometry-noise) after changing it.
- **A steering jump:** a steering angle that changes by more than a quarter turn within one step is not steering, since the reading
  was set anew or flipped by half a turn. That module's displacement is taken along the end angle, as with the option off. A module
  that reverses its drive direction keeps its steering angle while its distance runs backwards, and needs no special case.

`isMidpointSteeringAngleEnabled = false` takes the end angle, as WPILib does.

### The slip rejection

A step's translation is the rigid motion that fits all modules best, so a module that spins or skids pulls it: one of four modules
slipping by 2 cm moves the step by 5 mm. With `moduleSlipRejectionSpeedMetersPerSecond` above zero, a module that disagrees with
the others gets less say. Zero turns it off.

Given the gyro's yaw change, each module implies the chassis translation on its own. The step's translation becomes the weighted
mean of these, where a module's weight falls with its distance from the others: a half at the setting times the step's duration, a
fifth at twice that. The setting is a speed, so it means the same at any odometry rate. The default,
0.5, is 2 mm on a 4 ms step and 1 cm on a 20 ms step.

- **When it helps:** while one module slips and the others agree, such as one wheel unloaded or on a slick patch. In the example
  above, at a scale of 2 mm, under 0.1 mm of the slip is left in the step.
- **When it does not:** it cannot tell which modules are right. When most of them slip alike, such as three of four spinning by the
  same amount under hard acceleration, it follows them, and the step is farther off than the fit of all modules (the whole slip
  instead of three quarters of it). When two of four slip alike, it stays between the pairs, as the fit does. A slip of about the
  scale is only partly rejected.
- **What it does on real matches:** a gain of a few percent, in hard driving ([the comparison](#checked-on-recorded-matches)).
- **Choosing the value:** modules disagree a little on every step, from encoder noise and timing. A value near that ordinary
  disagreement takes weight from good modules; a large one does nothing. `getLatestKinematicResidualMeters()` divided by the
  step's duration, while driving without slipping, shows the ordinary disagreement as a speed.
- **What stays as it was:** the step's rotation, its kinematic residual, its wheel yaw change and its standard deviations are still
  those of the fit of all modules. The noise formula so keeps describing a step from the signals it carries, as `gtsamcalibrator`
  recomputes it from a log, and a step in which a module disagreed stays less trusted. A gyro jump's step, and a drive with fewer
  than three modules, keep the fit of all modules. With an off-center module layout the translation also differs slightly from
  the fit's whenever the wheels' yaw change differs from the gyro's, since it takes the gyro's.

### The wheels' grip

A tire only pushes while it slips a little. While a robot speeds up, its wheels run ahead of it, and while it brakes they fall behind, so
the wheels measure a motion the robot does not make: at 5 m/s² they are off by about 0.15 m/s, and wheels that spin up at once by far
more. Taken as the robot's motion, that moves the pose a little too far in every hard start, stop and turn, and the tags pull it back.

The step builder follows the robot instead: its velocity follows the wheels' velocity with a short lag, `wheelGripLagSeconds`, and never
changes faster than the tires' grip allows, `wheelGripMaximumAccelerationMetersPerSecondSquared`. The translation of a step is that
robot's.

- **When it helps:** in every acceleration, and the most when the wheels spin up or lock.
- **When it does nothing:** at a steady velocity the robot and its wheels move alike, so distances, the
  [wheel scale](#the-wheel-scale) and calm driving stay as they were.
- **When it does not help:** in a collision, or when pushing another robot. What stops the robot then is not its wheels, and the robot
  slows down faster than any grip. The tags correct that.
- **Choosing the values:** the defaults suit rubber or nitrile tread on carpet. The lag grows as the tread wears, and its exact value
  matters little. The grip is about the friction coefficient times 9.8 m/s². A value that is too low is worse than one that is too high,
  since it holds the pose back in real accelerations; above the real grip the model only limits less.
- **What stays as it was:** the step's rotation, which comes from the gyro, and its quality signals. The noise formula takes the length of
  the robot's motion.

`wheelGripLagSeconds = 0` turns it off: the robot then moves exactly as its wheels, as in WPILib's swerve odometry.

### The raw readings

Each step also carries what the sensors read over it, before anything is fitted. The localizer does not use the readings. They are saved
in [batch files](logging-and-replay.md#batch-files) for [`gtsamcalibrator
swerve`](../calibration/calibrating-a-robot.md#the-swerve-modules), which calibrates the modules against each other, so any log a robot
has can be used for that.

- The gyro's yaw change. On a gyro jump it holds the jump, which the step's motion does not.
- Every module's readings: the change of its drive distance and its steering angle at the step's start and end, as a list of
  `SwerveModuleReading` in the order of the module locations.

What they cost, with four modules:

| Where | Cost |
| --- | --- |
| Each step, in every batch message, except to a coprocessor, and in the batch file | 108 bytes on a step of 158: 12 for the gyro's reading and the count, 24 per module. At 250 steps a second 27 kB a second and 1.6 MB a minute; at 50 steps a second 5.4 kB a second and 0.3 MB a minute. |
| The step builder, in the robot program | 248 bytes per step in 7 short-lived objects, of the 1.7 kB the builder allocates per step in all (measured on a desktop JVM, one sample per call). |
| The localizer, where it reads the message | Nothing allocated: it checks the readings' bytes and reads past them. `GTSAMCoprocessorRunner` leaves them out of what it sends. |

They are recorded by default, so a log recorded for another reason can calibrate the modules later. To leave the module readings out,
set `shouldRecordModuleReadings = false` in the `OdometryStepConfig`. A step then carries 12 bytes instead of 108, and moves the robot
exactly as before, but `gtsamcalibrator swerve` cannot use the log. A step made without the step builder has no module readings
either.

The same tools need the modules' locations, which a batch file carries once, in its config. Set them there and make the step builder
from the same array, so the two cannot differ:

```java
config.swerveModuleLocations = MODULE_LOCATIONS;
GTSAMOdometryStepBuilder stepBuilder = new GTSAMOdometryStepBuilder(config.swerveModuleLocations);
```

### Checked on recorded matches

The midpoint steering angle, the slip rejection and the noise formula were compared on the logs of 32 matches of two swerve robots (not
public), replayed offline. The reference is the pose solves of frames with two or more tags. They have errors of their own, which are
part of every number, so the numbers compare settings; they are not the odometry's accuracy.

| Setting | What changed on the 32 matches |
| --- | --- |
| Midpoint steering angle on | The mean difference over 0.5 to 3 s fell by 0.4 mm, and in 25 of the matches. |
| Slip rejection at 0.5 | The mean difference over 0.5 to 3 s fell from 145 to 139 mm: it fell in 22 of the matches and rose in the others. Values from 0.4 to 0.7 did about as well, and on neither robot was the best value outside that range. The gain is in hard driving: windows with little wheel current did not change. |
| The noise formula | On one robot, the standard deviations that fit the errors over 0.5 to 2 s best were 0.8 to 1.1 times the formula's with 0.02 per square root of a meter. On the other they were 0.3 times, but its pose solves are too weak a reference to lower the defaults by. |

At a lower odometry rate the midpoint angle matters more: on one of the robots' logs, thinned from 250 to 100 and 50 Hz, the mean
difference fell by 0.4, 1.2 and 2.5 mm.

## The settings

`OdometryStepConfig` holds the noise formula's values, the builder's thresholds and its options. The builder checks them when it is
created: the floors, the collision factor, the four thresholds and the grip's acceleration must be above zero, and the other values zero or more. A floor of zero
would give a robot at rest a standard deviation of zero.

The [noise formula](#the-noise-formula):

| Field | Default | What it does |
| --- | --- | --- |
| `translationStandardDeviationFloorMetersPerSquareRootSecond` | 0.003 | The translation noise after one second at rest. |
| `translationStandardDeviationMetersPerSquareRootMeter` | 0.1 | The translation noise after driving one meter. Far more than a good drive's on a calm lap: it is what hard driving, pushes and slips leave. |
| `kinematicResidualSpeedGainSquareRootSeconds` | 0.1 | The translation noise, in meters, after one second of wheels disagreeing at 1 m/s. |
| `yawMismatchSpeedGainMeterSquareRootSecondsPerRadian` | 0.015 | The translation noise, in meters, after one second of wheels and gyro disagreeing at 1 rad/s. |
| `rotationStandardDeviationFloorRadiansPerSquareRootSecond` | 0.0015 | The rotation noise after one second without turning. |
| `rotationStandardDeviationRadiansPerSquareRootRadian` | 0.002 | The rotation noise after turning one radian. |
| `gyroJumpRotationStandardDeviationRadians` | 0.035 (2°) | The rotation noise of a gyro jump's step, which takes its rotation from the wheels. |
| `collisionStandardDeviationFactor` | 3 | What the standard deviations are multiplied by during a collision. |

The thresholds of a gyro jump and a collision:

| Field | Default | What it does |
| --- | --- | --- |
| `unexpectedGyroJumpThresholdRadians` | 0.5 | A wheel versus gyro mismatch beyond this is a gyro jump at any time. |
| `expectedGyroJumpThresholdRadians` | 0.0087 (0.5°) | Within the window after `expectGyroJump`, a mismatch beyond this is a gyro jump. |
| `expectedGyroJumpWindowSeconds` | 0.25 | How long that window lasts after `expectGyroJump`. |
| `collisionHorizontalAccelerationThresholdG` | 2 | A horizontal acceleration beyond this, in g, is a collision. |
| `collisionTiltThresholdDegrees` | 5 | A pitch or roll beyond this, in degrees, is a collision. |
| `collisionHoldSeconds` | 0.25 | How long after a collision its steps keep the collision factor. |

The [options](#the-builders-options):

| Field | Default | What it does |
| --- | --- | --- |
| `isMidpointSteeringAngleEnabled` | `true` | Whether a module's displacement is the chord along its [midpoint steering angle](#the-midpoint-steering-angle) instead of the driven distance along its end angle. |
| `moduleSlipRejectionSpeedMetersPerSecond` | 0.5 | Above zero, a module whose translation is this speed times the step's duration away from the others' gets half the weight in the step's translation: the [slip rejection](#the-slip-rejection). |
| `wheelGripLagSeconds` | 0.03 | How long the robot's velocity takes to follow its wheels': the [wheels' grip](#the-wheels-grip). Zero turns it off. |
| `wheelGripMaximumAccelerationMetersPerSecondSquared` | 10 | The acceleration the tires' grip allows. Above zero. |
| `shouldRecordModuleReadings` | `true` | Whether every step carries [what each module read](#the-raw-readings), for `gtsamcalibrator swerve`. The motion is the same either way. |
