# Configuration reference

Every setting is a public field of `GTSAMLocalizerConfig` and the classes it holds, with a default that suits a typical robot. Usually
only the tags and the cameras need setting. The localizer copies the config when it starts, so a change takes effect at the next
`runner.start(...)`. All times are seconds on the robot clock; angles are radians, and the tables give a default in degrees in
brackets where that reads better.

Start from a field layout:

```java
GTSAMLocalizerConfig config = GTSAMLocalizerConfig.createFromLayout(AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField));
```

The C++ `LocalizerConfig` has the same fields with the same names (its recovery settings are a `LocalizerConfig::Reinit`, and its gyro tilt a `LocalizerConfig::GyroTilt`).
`OdometryStepConfig` is Java only.

## The field and the solver

| Field | Default | What it does |
| --- | --- | --- |
| `tags` | from the layout | Each tag's pose and size, by ID (`TagConfig`). Detections of other tags are ignored. |
| `tagEstimation` | tags fixed | Whether and how tag poses are learned; see [below](#tag-estimation). |
| `cameras` | none | Each camera, by the ID its frames carry; see [below](#cameras). |
| `fieldLengthMeters`, `fieldWidthMeters` | 16.541, 8.069 | The field's size; pose candidates outside it are not trusted. The defaults are the 2026 field's. |
| `poseKeyRateHertz` | 50 | The rate of the time grid of robot poses the smoother estimates. Odometry connects them. |
| `smootherLagSeconds` | 2.0 | How far back the smoother keeps poses. A frame captured before that is rejected. |
| `relinearizeSkip` | 1 | How many smoother updates pass between checks for variables to relinearize. At least 1. A larger value saves a little computing time, and after a collision the pose then comes back in larger steps. |
| `covarianceIntervalSeconds` | 0.1 | The shortest time between recalculations of the pose covariance, which costs solver time. After an uncertain odometry step, such as a bridged gap, it is recalculated at the next update. |
| `huberThreshold` | 1.345 | The corner error, in standard deviations, beyond which the robust loss grows linearly. |
| `frameGateProbability` | 0.999 | A frame is rejected when its chi-square value is above this quantile. |
| `maximumFrameWaitSeconds` | 0.1 | A frame captured up to this long after the newest odometry waits for it; a later one is rejected. |
| `planarHeightStandardDeviationMeters` | 0.001 | How much the robot's height may vary: the flat floor. With the gyro's tilt in use, its own two values apply instead. |
| `planarTiltStandardDeviationRadians` | 0.001 | How much its roll and pitch may vary. |
| `gyroTilt` | off | Whether the cameras tilt with the robot by the gyro's roll and pitch; see [below](#the-gyros-tilt). |
| `degradedAfterSeconds` | 1.5 | Health becomes DEGRADED after this long without an accepted frame. |
| `lostAfterSeconds` | 5.0 | Health becomes LOST after this long without one. |

## Odometry

| Field | Default | What it does |
| --- | --- | --- |
| `odometryScale` | 1.0 | How many times farther the robot really moves than its odometry reports, which corrects a wheel radius error. |
| `odometryScaleMode` | `FIXED` | Whether the scale is estimated (`ESTIMATED`), starting from `odometryScale`. |
| `odometryScalePriorStandardDeviation` | 0.01 | The prior of an estimated scale. |
| `maximumOdometryStepSeconds` | 0.5 | Steps longer than this are dropped as invalid. |
| `maximumOdometryStepMeters`, `maximumOdometryStepRadians` | 1.0, 1.0 | Steps that move or turn more than this are dropped as invalid. |
| `maximumOdometryGapSeconds` | 2.0 | A gap up to this long, such as a CAN dropout, is bridged by a step that allows any motion the robot could make in it. A longer jump that the next step confirms is a clock change: the localizer starts over without a pose. |
| `maximumSpeedMetersPerSecond` | 6.0 | The robot's top speed, for bridging gaps. |
| `maximumAngularSpeedRadiansPerSecond` | 12.57 (4π) | Its top turn rate, for bridging gaps. |
| `swerveModuleLocations` | none | The swerve modules' locations relative to the robot's center, in the order of the wheel positions. The localizer does not use them: a batch file carries them in its config, for the offline tools that calibrate the modules from the steps' [raw readings](odometry.md#the-raw-readings). |

## The gyro's tilt

`GyroTiltConfig`, in `config.gyroTilt`: for a robot that leans, as on [ramps and bumps](odometry.md#ramps-and-bumps).

| Field | Default | What it does |
| --- | --- | --- |
| `isEnabled` | false | Whether the cameras tilt with the robot, by the roll and pitch each odometry step carries. |
| `heightStandardDeviationMeters` | 0.1 | How much the robot's height may vary, instead of `planarHeightStandardDeviationMeters`. A robot whose center rises by two or three times this on a ramp still fits. |
| `tiltStandardDeviationRadians` | 0.035 (2°) | How far the gyro's roll and pitch may be from the real ones, instead of `planarTiltStandardDeviationRadians`. |

## Input limits

| Field | Default | What it does |
| --- | --- | --- |
| `maximumAbsolutePixel` | 100000 | Frames with a corner beyond this many pixels are dropped as invalid. |
| `maximumAbsoluteFieldCoordinateMeters` | 100 | Input poses with a coordinate beyond this are dropped as invalid. |
| `minimumStandardDeviation`, `maximumStandardDeviation` | 1e-6, 1e3 | Input standard deviations are kept within these, which keeps the solver well conditioned. |

## When something is estimated

| Field | Default | What it does |
| --- | --- | --- |
| `estimationReportIntervalSeconds` | 1.0 | The shortest time between estimation reports in the results. The estimated quantities' covariances, which the gate uses, are recalculated at the same rate. |
| `estimationUpdateIntervalSeconds` | 0.1 | The shortest time between smoother updates. Estimated tags tie the whole graph together, which makes an update far more expensive; between updates the pose follows odometry, and new frames wait. |

## Cameras

`CameraConfig`, one per camera, in `config.cameras` by camera ID.

| Field | Default | What it does |
| --- | --- | --- |
| `robotToCamera` | identity | The camera's pose relative to the robot's origin (the point odometry tracks, normally the robot's center on the floor), in WPILib's convention: x forward, y left, z up, the camera looking along its own x axis. |
| `intrinsics` | zeros | The lens model: `fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6`. `setIntrinsics(cameraMatrix, distortionCoefficients)` fills it from PhotonVision's calibration. |
| `pixelStandardDeviation` | 1.5 | The standard deviation of a detected corner, in pixels. |
| `tagShiftStandardDeviationPixels` | 15 | How far a whole tag may be shifted in the picture, all four corners alike, in pixels. See [Cameras](cameras.md#pixel-noise). |
| `timeOffsetSeconds` | 0 | How much later than its reported capture time the camera really captures, in seconds; negative if earlier. |
| `captureTimeStandardDeviationSeconds` | 0.01 | How far a frame's real capture time may be from its reported one, frame to frame, in seconds. Zero trusts the timestamps exactly. See [Cameras](cameras.md#time). |
| `mountMode`, `intrinsicsMode`, `timeOffsetMode` | `FIXED` | Whether each is estimated. |
| `mountPriorStandardDeviations` | 0.01 m and 0.0175 rad (1°) on every axis | The prior of an estimated mount, in the camera's own frame. |
| `intrinsicsPriorStandardDeviations` | 5 px; 0.01 radial; 0.001 tangential | The prior of estimated intrinsics, in the order of `intrinsics`. Set them from how good the calibration is. |
| `timeOffsetPriorStandardDeviationSeconds` | 0.005 | The prior of an estimated time offset. |

## Tag estimation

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

## Recovery

`ReinitConfig`, in `config.reinit`. Recovery runs only while the localizer is LOST, while the frames keep contradicting its pose, or when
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

## Odometry step builder

`OdometryStepConfig` is the optional step builder's: its noise formula, its thresholds for gyro jumps and collisions, and its options
(the midpoint steering angle, the slip rejection, the wheels' grip, and whether the module readings are recorded). Its fields are listed on the
[odometry](odometry.md#the-settings) page.
