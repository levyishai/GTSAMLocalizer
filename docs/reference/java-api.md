# Java API

The full Javadoc is at **[levyishai.github.io/GTSAMLocalizer/javadoc](https://levyishai.github.io/GTSAMLocalizer/javadoc/)**, built with
the newest release or development build, so it can be ahead of an installed release. Everything is in `com.levyishai.gtsamlocalizer` and
its packages. This page is a map of the classes a robot program uses.

## Running the localizer

| Class | Package | What it is |
| --- | --- | --- |
| `GTSAMLocalizerRunner` | `runner` | The interface robot code talks to: `start`, `submit`, `getStatus`, the map exports, `startWritingBatches`, `close`. |
| `GTSAMAsyncRunner` | `runner` | Solves on a thread of its own; the robot loop never waits. |
| `GTSAMCoprocessorRunner` | `runner` | Solves on a coprocessor, over NetworkTables ([solving on a coprocessor](../using/coprocessor.md)). |
| `GTSAMInlineRunner` | `runner` | Solves on the calling thread: for robots whose solve fits the loop, and for replays. |
| `RunnerStatus`, `FaultCode` | `runner` | The newest result, solve times, stall, overload, queue depth, drops, whether the latest batch was dropped, and faults. A WPILib protobuf type, to log as one value. |
| `SubmitReport` | `runner` | What happened to a submitted batch: taken whole, without its frames, or dropped. The status reports the same of the latest batch. A batch that `GTSAMAsyncRunner` drops for a full queue still gets its reset, reinitialization request and map freeze to the localizer, with the next batch the runner takes; a batch dropped because the runner is closed, the batch cannot be encoded, or a coprocessor has no session leaves nothing. |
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
| `GTSAMOdometryStepBuilder` | An optional helper that makes odometry steps from swerve module positions and the gyro. |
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
| `GTSAMLocalizerResult` | One loop's result: the pose and its time, the covariance and standard deviations, the health, the frame reports, recovery events, the estimation report, the input problem counts and the turned cameras. A WPILib protobuf type. |
| `Health` | `OK`, `DEGRADED` or `LOST`. |
| `FrameReport`, `FrameDecision` | Each frame's decision: accepted, or why it was rejected. |
| `ReinitEvent` | A recovery, with the candidates that agreed. |
| `EstimationReport`, `QuantityEstimate`, `QuantityKind`, `TagObservationStatistics` | What is being learned, how sure it is, and how each tag was seen. |
| `TurnedCamera` | A camera that was [turned on its mount](../using/cameras.md#a-camera-that-was-hit), and by how much. |
| `InputProblemCounts` | The inputs the localizer dropped, by kind. |

## Protobuf

`RunnerStatus` and `GTSAMLocalizerResult` implement WPILib's `ProtobufSerializable`: `RunnerStatus.proto` and
`GTSAMLocalizerResult.proto` pack and unpack them, the result with everything it holds and the status with its result. AdvantageKit
inputs, WPILib's data log and NetworkTables take them as one value each ([logging and replay](../using/logging-and-replay.md)). The
messages are defined in `gtsamlocalizer.proto`, which the jar carries, with WPILib's own protobuf poses; their generated classes are
in the `proto` package, and the types that implement WPILib's `Protobuf` in `runner.proto` and `result.proto`. A value an older version
of the library does not know, in a log of a newer one, reads as the value robot code trusts least: a `LOST` health, a rejected frame,
an `UNEXPECTED_EXCEPTION` fault code.

## Wire format

`wireformat.WireFormat` encodes and decodes configs, batches and results as bytes: what crosses JNI and what batch files hold. Logs
use the protobuf types instead. `wireformat.BatchFileWriter` writes batch files.

## Threads

Call all of a runner's methods from one thread, normally the robot's main loop. `GTSAMCoprocessorRunner` completes the futures of its
exports inside `getStatus()`, so never wait for one on that thread. `GTSAMFallbackPolicy`, `GTSAMSmartPoseProvider` and
`GTSAMOdometryStepBuilder` are not thread-safe either: call each from one thread.
