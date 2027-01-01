# Configuration

There are many settings, and a team sets a few. This page sorts them into four groups:

| Group | What it holds | What to do |
| --- | --- | --- |
| [Your robot](#your-robot) | What only you know: the cameras, the modules, the gyro | Set it before the first drive. |
| [Measured values](#measured-values) | What is a little different on every robot: exact camera mounts, camera delays, the wheel scale | Measure it once with `gtsamcalibrator`. |
| [Options](#options) | What some teams want: learning the field, a coprocessor | Leave it off until you need it. |
| [Advanced](#advanced) | How the solver works: noise, gates, recovery | Leave it alone. |

The first three are fields of `GTSAMLocalizerConfig` and its cameras. The fourth is in `config.advanced`, and in each camera's `noiseValues`, out of
the way. Every field is in the [reference](#reference) below.
The localizer copies the config when it starts, so a change takes effect at the next `runner.start(...)`. The
[advanced example](../getting-started/examples.md#advanced) has one constants file with the first three groups and nothing of the fourth.

## Your robot

| What | Where | How to get it |
| --- | --- | --- |
| The field's tags | `GTSAMLocalizerConfig.createFromLayout(layout)` | WPILib's layout for the field your event uses: for 2026, welded or AndyMark. |
| Each camera's place | `CameraConfig.robotToCamera` | From CAD, as a start. A camera turned by 5° from where the config says costs more accuracy than any other setting. |
| Each camera's lens | `CameraConfig.setIntrinsics(...)` | PhotonVision reports it once you have calibrated the camera there, at the resolution it runs at. |
| The modules' places | `new GTSAMOdometryStepBuilder(moduleLocations, ...)` | From the drivetrain's constants. |
| The gyro's pitch and roll | `stepBuilder.addSamples(...)` | Pass them in, and [check their signs](odometry.md#ramps-and-bumps) once: lift the robot's nose, and the pitch must be negative; lift its left side, and the roll must be positive. |
| Where the robot starts | `batch.addReset(...)` | The pose your autonomous starts at. |

```java
GTSAMLocalizerConfig config = GTSAMLocalizerConfig.createFromLayout(AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField));

CameraConfig frontCamera = new CameraConfig();
frontCamera.robotToCamera = ROBOT_TO_FRONT_CAMERA;
frontCamera.setIntrinsics(cameraMatrix, distortionCoefficients);    // as PhotonVision reports them
config.cameras.put(FRONT_CAMERA_ID, frontCamera);
```

That is a complete config.

## Measured values

These start from a fair guess, and the robot drives without them. Measuring them makes the pose better, in this order:

| What | Where | Without it |
| --- | --- | --- |
| Each camera's exact place | `CameraConfig.robotToCamera` | A mount from CAD is usually a centimeter and a degree or two off. |
| Each camera's delay | `CameraConfig.timeOffsetSeconds` | A few milliseconds: it shows while the robot turns fast. |
| The wheel scale | `config.odometryScale` | Worn tread makes distances a percent or so too long. It shows while no tag is in view. |

[Calibrating a robot](../calibration/calibrating-a-robot.md) explains how, from one log. Do it again after a camera was hit or moved, and
after new tread.

## Options

| You want to | Set |
| --- | --- |
| Learn where a field's tags really are | `config.tagEstimation`; see [learning the field](learning.md) |
| Check a camera's mount while driving | `CameraConfig.mountMode`; see [learning a camera's mount](learning.md#learning-a-cameras-mount) |
| Solve on a coprocessor instead of the robot | `new GTSAMCoprocessorRunner(...)` in place of `GTSAMAsyncRunner`; see [solving on a coprocessor](coprocessor.md) |
| Run a camera far from 1280×800 | The camera's `noiseValues.pixelStandardDeviation` and `noiseValues.tagShiftStandardDeviationPixels`, scaled with the picture's width; see [pixel noise](cameras.md#pixel-noise) |
| Drive faster than 6 m/s, or turn faster than two turns a second | `maximumSpeedMetersPerSecond`, `maximumAngularSpeedRadiansPerSecond` |
| Make the batch files smaller | `OdometryStepConfig.shouldRecordModuleReadings` |

## Advanced

Everything in `config.advanced`, in each camera's `noiseValues` and in `OdometryStepConfig`: how far a corner may be off, how much the wheels are
trusted, when a frame is rejected, how recovery decides, how the solver works. The defaults are meant for every robot, and most of them can be half or twice as large without much of a difference. A
pose that is off almost never comes from here. Look at [your robot](#your-robot) and the [measured values](#measured-values) first, and at
[troubleshooting](troubleshooting.md).

If you do change one, compare it on a log of your own, solved with and without the change:
[`gtsamcalibrator benchmark`](../calibration/gtsamcalibrator.md) takes the changed settings in a `--priors` file.

Three are worth knowing:

- **`config.advanced.gyroTilt`** is on, and tilts the cameras with the robot. The only reason to turn it off is a gyro whose pitch and roll you cannot
  pass with the right signs.
- **A simulation is too perfect** for these defaults: with tags exactly in place and cameras without blur, smaller noise values give a
  steadier pose.
- **Calibrations leave some of them out** by themselves, such as the gyro's tilt and the tags' shift, since those stand for the errors a
  calibration measures.

# Reference

Every field. All times are seconds on the robot clock; angles are radians, and the tables give a default in degrees in brackets where that
reads better. The C++ `LocalizerConfig` has the same fields with the same names, but without `advanced` and `noiseValues`: they are all in one list (its recovery settings are a `LocalizerConfig::Reinit`, and
its gyro tilt a `LocalizerConfig::GyroTilt`). `OdometryStepConfig` is Java only.

## What a team sets

### The field

| Field | Default | What it does |
| --- | --- | --- |
| `tags` | from the layout | Each tag's pose and size, by ID (`TagConfig`). Detections of other tags are ignored. |
| `tagEstimation` | tags fixed | Whether and how tag poses are learned; see [below](#tag-estimation). |
| `cameras` | none | Each camera, by the ID its frames carry; see [below](#cameras). |
| `fieldLengthMeters`, `fieldWidthMeters` | 16.541, 8.069 | The field's size; pose candidates outside it are not trusted. The defaults are the 2026 field's. |
| `advanced` | | Everything a team leaves alone; see [below](#in-configadvanced). |

### Odometry

| Field | Default | What it does |
| --- | --- | --- |
| `odometryScale` | 1.0 | How many times farther the robot really moves than its odometry reports, which corrects a wheel radius error. |
| `odometryScaleMode` | `FIXED` | Whether the scale is estimated (`ESTIMATED`), starting from `odometryScale`. |
| `odometryScalePriorStandardDeviation` | 0.01 | The prior of an estimated scale. |
| `maximumSpeedMetersPerSecond` | 6.0 | The robot's top speed, for bridging gaps. |
| `maximumAngularSpeedRadiansPerSecond` | 12.57 (4π) | Its top turn rate, for bridging gaps. |
| `swerveModuleLocations` | none | The swerve modules' locations relative to the robot's center, in the order of the wheel positions. The localizer does not use them: a batch file carries them in its config, for the offline tools that calibrate the modules from the steps' [raw readings](odometry.md#the-raw-readings). |

### Cameras

`CameraConfig`, one per camera, in `config.cameras` by camera ID.

| Field | Default | What it does |
| --- | --- | --- |
| `robotToCamera` | identity | The camera's pose relative to the robot's origin (the point odometry tracks, normally the robot's center on the floor), in WPILib's convention: x forward, y left, z up, the camera looking along its own x axis. |
| `intrinsics` | zeros | The lens model: `fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6`. `setIntrinsics(cameraMatrix, distortionCoefficients)` fills it from PhotonVision's calibration. |
| `timeOffsetSeconds` | 0 | How much later than its reported capture time the camera really captures, in seconds; negative if earlier. |
| `noiseValues` | | How far its corners and timestamps may be off; see [below](#a-cameras-noise). |
| `mountMode`, `intrinsicsMode`, `timeOffsetMode` | `FIXED` | Whether each is estimated. |
| `mountPriorStandardDeviations` | 0.01 m and 0.0175 rad (1°) on every axis | The prior of an estimated mount, in the camera's own frame. |
| `intrinsicsPriorStandardDeviations` | 5 px; 0.01 radial; 0.001 tangential | The prior of estimated intrinsics, in the order of `intrinsics`. Set them from how good the calibration is. |
| `timeOffsetPriorStandardDeviationSeconds` | 0.005 | The prior of an estimated time offset. |

### Tag estimation

`TagEstimationConfig`, in `config.tagEstimation`. The presets `TagEstimationConfig.createLearn()` and `createLearnFull()` cover the usual
cases; see [learning the field](learning.md).

| Field | Default | What it does |
| --- | --- | --- |
| `mode` | `FIXED` | Whether tag poses are estimated. |
| `gauge` | `AVERAGE` | What holds the learned map in place: the layout's average, or one reference tag (`REFERENCE_TAG`). |
| `referenceTagID` | 8 | The tag held with `REFERENCE_TAG`. |
| `referenceTagHold` | `FULL_POSE` | Which parts of the reference tag's pose are held: all of it, or only its x, y and yaw (`PLANAR_POSE`). |
| `priorPositionStandardDeviationMeters` | 0.02 | The prior every estimated tag gets at its layout pose, per translation axis. |
| `priorAngleStandardDeviationRadians` | 0.026 (1.5°) | The same prior, per rotation axis. |
| `referenceTagHoldStandardDeviation` | 1e-4 | How tightly the reference tag's held parts are held. |

## In config.advanced

`AdvancedConfig`, in `config.advanced`.

### The solver

| Field | Default | What it does |
| --- | --- | --- |
| `poseKeyRateHertz` | 50 | The rate of the time grid of robot poses the smoother estimates. Odometry connects them. |
| `smootherLagSeconds` | 2.0 | How far back the smoother keeps poses. A frame captured before that is rejected. |
| `relinearizeSkip` | 1 | How many smoother updates pass between checks for variables to relinearize. At least 1. A larger value saves a little computing time, and after a collision the pose then comes back in larger steps. |
| `covarianceIntervalSeconds` | 0.1 | The shortest time between recalculations of the pose covariance, which costs solver time. After an uncertain odometry step, such as a bridged gap, it is recalculated at the next update. |
| `huberThreshold` | 1.345 | The corner error, in standard deviations, beyond which the robust loss grows linearly. |
| `frameGateProbability` | 0.999 | A frame is rejected when its chi-square value is above this quantile. |
| `maximumFrameWaitSeconds` | 0.1 | A frame captured up to this long after the newest odometry waits for it; a later one is rejected. |
| `planarHeightStandardDeviationMeters` | 0.001 | How much the robot's height may vary: the flat floor. With the gyro's tilt in use, its own two values apply instead. |
| `planarTiltStandardDeviationRadians` | 0.001 | How much its roll and pitch may vary. |
| `reinit` | | When and how it finds the robot again; see [below](#recovery). |
| `gyroTilt` | on | Whether the cameras tilt with the robot by the gyro's roll and pitch; see [below](#the-gyros-tilt). |
| `degradedAfterSeconds` | 1.5 | Health becomes DEGRADED after this long without an accepted frame. |
| `lostAfterSeconds` | 5.0 | Health becomes LOST after this long without one. |

### The gyro's tilt

`GyroTiltConfig`, in `config.advanced.gyroTilt`: for a robot that leans, as on [ramps and bumps](odometry.md#ramps-and-bumps).

| Field | Default | What it does |
| --- | --- | --- |
| `isEnabled` | true | Whether the cameras tilt with the robot, by the roll and pitch each odometry step carries. A step without them counts as level. |
| `heightStandardDeviationMeters` | 0.1 | How much the robot's height may vary, instead of `planarHeightStandardDeviationMeters`. A robot whose center rises by two or three times this on a ramp still fits. |
| `tiltStandardDeviationRadians` | 0.035 (2°) | How far the gyro's roll and pitch may be from the real ones, instead of `planarTiltStandardDeviationRadians`. |

### Input limits

| Field | Default | What it does |
| --- | --- | --- |
| `maximumOdometryStepSeconds` | 0.5 | Steps longer than this are dropped as invalid. |
| `maximumOdometryStepMeters`, `maximumOdometryStepRadians` | 1.0, 1.0 | Steps that move or turn more than this are dropped as invalid. |
| `maximumOdometryGapSeconds` | 2.0 | A gap up to this long, such as a CAN dropout, is bridged by a step that allows any motion the robot could make in it. A longer jump that the next step confirms is a clock change: the localizer starts over without a pose. |
| `maximumAbsolutePixel` | 100000 | Frames with a corner beyond this many pixels are dropped as invalid. |
| `maximumAbsoluteFieldCoordinateMeters` | 100 | Input poses with a coordinate beyond this are dropped as invalid. |
| `minimumStandardDeviation`, `maximumStandardDeviation` | 1e-6, 1e3 | Input standard deviations are kept within these, which keeps the solver well conditioned. |

### When something is estimated

| Field | Default | What it does |
| --- | --- | --- |
| `estimationReportIntervalSeconds` | 1.0 | The shortest time between estimation reports in the results. The estimated quantities' covariances, which the gate uses, are recalculated at the same rate. |
| `estimationUpdateIntervalSeconds` | 0.1 | The shortest time between smoother updates. Estimated tags tie the whole graph together, which makes an update far more expensive; between updates the pose follows odometry, and new frames wait. |

### Recovery

`ReinitConfig`, in `config.advanced.reinit`. Recovery runs only while the localizer is LOST, while the frames keep contradicting its pose, or when
a batch requests it (`batch.requestReinit()`); see [recovery](health-and-fallback.md#recovery).

| Field | Default | What it does |
| --- | --- | --- |
| `isEnabled` | true | Whether recovery is on. |
| `rewindBufferSeconds` | 5.0 | How much of the past is replayed after a recovery. Keep it above `candidateWindowSeconds`; a warning says so otherwise. |
| `candidateWindowSeconds` | 1.0 | Candidates older than this are forgotten. |
| `agreementDistanceMeters`, `agreementAngleRadians` | 0.15, 0.035 (2°) | Candidates agree when, moved to the same time by odometry, they are this close. When the pose turned out wrong, the odometry is in doubt too, and they may differ by the distance it says the robot drove between them on top. |
| `minimumAgreeingCandidates` | 3 | A recovery needs this many agreeing candidates, or two from different cameras. |
| `maximumSingleTagAmbiguity` | 0.2 | A single-tag candidate is trusted only below this ambiguity. |
| `singleTagHeadingToleranceRadians` | 0.175 (10°) | A single-tag candidate is trusted only when its heading is this close to the gyro's, which rejects the flipped one of a tag's two solutions. It then takes the gyro's heading. |
| `maximumCandidateTagDistanceMeters` | 8.0 | A candidate whose frame is in the same batch is trusted only when the camera was at most this far from the frame's tags on average. Without its frame, a candidate is not checked against tags or corners. |
| `maximumCandidateReprojectionErrorPixels` | 50 | The corners of such a frame, projected from the candidate's pose, must land within this RMS. |
| `headingCorrectionMinimumAngleRadians` | 0.262 (15°) | A recovery takes the candidates' heading instead of the gyro's only when they disagree with the gyro by more than this. |
| `headingCorrectionMinimumSpanSeconds` | 0.5 | How long the candidates must disagree with the gyro by that angle before a recovery takes their heading. |
| `cooldownSeconds` | 0.2 | The shortest time between two recoveries. |
| `contradictionSeconds` | 0.2 | How long the frames must contradict the pose for a recovery that does not wait for LOST: no frame accepted for this long, at least five rejected as not fitting the pose or as out of view from it, and agreeing candidates since the last accepted frame. A value of `lostAfterSeconds` or more turns it off. |
| `positionStandardDeviationMeters`, `headingStandardDeviationRadians` | 0.05, 0.05 | The uncertainty a recovery gives the new pose. |

### A camera's noise

`CameraNoiseConfig`, in each camera's `noiseValues`: `frontCamera.noiseValues.pixelStandardDeviation`.

| Field | Default | What it does |
| --- | --- | --- |
| `pixelStandardDeviation` | 1.5 | The standard deviation of a detected corner, in pixels. |
| `tagShiftStandardDeviationPixels` | 15 | How far a whole tag may be shifted in the picture, all four corners alike, in pixels. See [Cameras](cameras.md#pixel-noise). |
| `captureTimeStandardDeviationSeconds` | 0.01 | How far a frame's real capture time may be from its reported one, frame to frame, in seconds. Zero trusts the timestamps exactly. See [Cameras](cameras.md#time). |

### Odometry step builder

`OdometryStepConfig` is the optional step builder's: its noise formula, its thresholds for gyro jumps and collisions, and its options
(the midpoint steering angle, the slip rejection, the wheels' grip, and whether the module readings are recorded). Made
without one, the step builder uses its defaults. Its fields are listed on the [odometry](odometry.md#the-settings) page.

## Runner limits

`GTSAMAsyncRunner`'s limits are arguments of its constructor, not fields of the config. The last argument is the clock that times the
waiting batches:

```java
GTSAMLocalizerRunner runner = new GTSAMAsyncRunner(0.2, 5, 50, System::nanoTime);
```

| Argument | Default | What it does |
| --- | --- | --- |
| `stallLimitSeconds` | 0.2 | The status reports a stall when the oldest waiting batch has waited longer than this. A robot that learns live may need a longer limit. |
| `backlogLimit` | 5 | From this many waiting batches on, a submitted batch loses its tag frames and pose candidates, and keeps its odometry and resets. |
| `queueCapacity` | 50 | From this many waiting batches on, submitted batches are dropped whole, and the status reports an overload. A batch dropped here leaves its reset, reinitialization request and map freeze for the next batch the runner takes. |

`GTSAMCoprocessorRunner`'s constructor takes the NetworkTables instance and the program's name before its limits, and the clock after
them: `new GTSAMCoprocessorRunner(NetworkTableInstance.getDefault(), name, 0.5, 25, System::nanoTime)`. The limits are `stallLimitSeconds` (0.5 by default: a stall once a batch has waited for its result longer
than this) and `backlogLimit` (25 by default: from this many batches waiting for their results on, a submitted batch loses its tag frames
and pose candidates, and while more wait, the status reports an overload). See
[solving on a coprocessor](coprocessor.md#when-something-goes-wrong). `GTSAMInlineRunner` has no limits: it solves each batch before
`submit` returns.
