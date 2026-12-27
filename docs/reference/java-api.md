# Java API

The full Javadoc is at **[levyishai.github.io/GTSAMLocalizer/javadoc](https://levyishai.github.io/GTSAMLocalizer/javadoc/)**, built from
the main branch, so it can be ahead of an installed release. Everything is in `com.levyishai.gtsamlocalizer` and its packages. This
page is a map of the classes a robot program uses.

## Running the localizer

| Class | Package | What it is |
| --- | --- | --- |
| `GTSAMLocalizerRunner` | `runner` | The interface robot code talks to: `start`, `submit`, `getStatus`, the map exports, `startWritingBatches`, `close`. |
| `GTSAMAsyncRunner` | `runner` | Solves on a thread of its own; the robot loop never waits. |
| `GTSAMCoprocessorRunner` | `runner` | Solves on a coprocessor, over NetworkTables ([solving on a coprocessor](../using/coprocessor.md)). |
| `GTSAMInlineRunner` | `runner` | Solves on the calling thread: for robots whose solve fits the loop, and for replays. |
| `RunnerStatus`, `FaultCode` | `runner` | The newest result and its bytes, solve times, stall, overload, queue depth, drops and faults. |
| `SubmitReport` | `runner` | What happened to a submitted batch: taken whole, without its frames, or dropped. |
| `GTSAMFallbackPolicy`, `FallbackDecision`, `FallbackReason` | `runner` | Whether to use the localizer or another pose source this loop. |
| `GTSAMSmartPoseProvider` | (root) | The pose now, or at any recent time, from the newest result and the odometry since. |
| `GTSAMLocalizer` | (root) | The native localizer itself, which the runners hold. Robot code rarely uses it directly; `calculateMapHash` is here. |
| `GTSAMLocalizerVersion` | (root) | `VERSION`, to log at startup. |

## Inputs

All in the root package.

| Class | What it is |
| --- | --- |
| `GTSAMCycleBatch` | One loop's inputs: `addOdometry`, `addTagFrame`, `addReset`, `addPoseCandidate`, `requestReinit`, `freezeMap`. |
| `OdometryStep` | The robot's motion between two times, with its standard deviations and optional quality signals and raw readings. |
| `SwerveModuleReading` | What one swerve module read over a step: its drive distance change and its steering angle at the start and end. |
| `GTSAMOdometryStepBuilder` | An optional helper that makes odometry steps from swerve module positions and the gyro, in the native library, or in Java when the native library cannot be used. |
| `TagFrame`, `TagObservation` | One camera frame: its capture time and each tag's four corners in pixels. |
| `PoseReset` | A known pose with its standard deviations. |
| `PoseCandidate` | A camera's pose solve, for recovery only. |
| `PoseStandardDeviations` | Six standard deviations: x, y, z, roll, pitch, yaw. |

## Configuration

In the `config` package: `GTSAMLocalizerConfig`, `CameraConfig`, `TagConfig`, `TagEstimationConfig`, `ReinitConfig`,
`OdometryStepConfig`, and the enums `EstimationMode`, `TagGauge` and `ReferenceTagHold`. See the
[configuration reference](../using/configuration.md).

## Results

In the `result` package:

| Class | What it is |
| --- | --- |
| `GTSAMLocalizerResult` | One loop's result: the pose and its time, the covariance and standard deviations, the health, the frame reports, recovery events, the estimation report and the input problem counts. |
| `Health` | `OK`, `DEGRADED` or `LOST`. |
| `FrameReport`, `FrameDecision` | Each frame's decision: accepted, or why it was rejected. |
| `ReinitEvent` | A recovery, with the candidates that agreed. |
| `EstimationReport`, `QuantityEstimate`, `QuantityKind`, `TagObservationStatistics` | What is being learned, how sure it is, and how each tag was seen. |
| `InputProblemCounts` | The inputs the localizer dropped, by kind. |

## Wire format

`wireformat.WireFormat` encodes and decodes configs, batches and results as bytes: what crosses JNI, what batch files hold, and what to log
for AdvantageKit (`WireFormat.decodeResult`). `wireformat.BatchFileWriter` writes batch files.

## Threads

Call all of a runner's methods from one thread, normally the robot's main loop. `GTSAMCoprocessorRunner` completes the futures of its
exports inside `getStatus()`, so never wait for one on that thread. `GTSAMFallbackPolicy`, `GTSAMSmartPoseProvider` and
`GTSAMOdometryStepBuilder` are not thread-safe either: call each from one thread.
