# C++ API

The core is plain C++17 on GTSAM and Eigen, with no WPILib, so offline tools, simulators and coprocessor programs can run the localizer
without robot code, as [`gtsamcalibrator`](../calibration/gtsamcalibrator.md) and the [coprocessor program](../using/coprocessor.md) do.
The Java API is a thin layer over it. Its headers are in `core/include/gtsamlocalizer/` in the repository; build it with CMake (see
the repository's README).

## One call per loop

Everything that arrived during the loop goes in as a batch, and the newest pose comes out:

```cpp
#include <gtsamlocalizer/Localizer.h>

using namespace gtsamlocalizer;

LocalizerConfig config;
config.tags[8] = {fieldToTag8, 0.1651};                       // the layout: each tag's pose and size
CameraConfig camera;
camera.robotToCamera = robotToFrontCamera;                    // WPILib's camera frame, as in robot code
camera.intrinsics = CameraModel::createIntrinsics(cameraMatrix, distortionCoefficients);   // PhotonVision's calibration
config.cameras[0] = camera;

Localizer localizer(config);

// Every loop:
CycleBatch batch;
batch.cycleID = loopCount;
batch.cycleTimeSeconds = nowSeconds;
batch.odometry = odometryStepsSinceLastLoop;                 // motions with 6 standard deviations, back to back
batch.tagFrames = framesSinceLastLoop;                       // camera ID, capture time, each tag's ID and 4 corners in pixels
batch.poseCandidates = cameraPoseSolves;                     // used only to recover
if (autonomousJustStarted)
    batch.resets.push_back({nowSeconds, startingPose, startingStandardDeviations});

const CycleResult result = localizer.process(batch);
if (result.hasPose)
    use(result.fieldToRobot, result.fieldXStandardDeviationMeters, result.health);
```

No exception ever leaves the library: an internal failure puts it in a fault state, and the result says so (`isFaulted`,
`faultMessage`).

## Main types

| Header | What it has |
| --- | --- |
| `Localizer.h` | `Localizer`: `process`, `exportMap`, `createEstimationReport`, `getConfigWarnings`, and for offline tools `refineMap` (a batch solve of the smoother's whole window, to convergence). |
| `LocalizerConfig.h` | `LocalizerConfig`, `CameraConfig`, `TagConfig`, `TagEstimationConfig`, `LocalizerConfig::Reinit`: the same fields as the Java config. |
| `LocalizerTypes.h` | The inputs (`CycleBatch`, `OdometryStep`, `TagFrame`, `PoseReset`, `PoseCandidate`) and outputs (`CycleResult`, `FrameReport`, `EstimationReport`). |
| `MapState.h`, `MapFile.h` | A learned map in memory; `MapFile::serialize` and `parse` for its text, `exportLayoutJson` for a WPILib layout, `exportCalibrationJson` for review. |
| `CameraModel.h` | The lens model: `createIntrinsics`, projection with its derivatives. |
| `WireFormat.h`, `BatchFile.h` | The binary format shared with Java, and batch files. |
| `SwerveOdometryStepBuilder.h`, `OdometryStepConfig.h` | The swerve step builder and its settings: steps from odometry samples, and a logged step built again from its raw readings. `gtsamcalibrator` [builds a log's steps again](../calibration/gtsamcalibrator.md#building-the-odometry-steps-again) with it; robot code's steps are built by the Java `GTSAMOdometryStepBuilder`, which it follows calculation by calculation. |
| `MessageLocalizer.h` | `MessageLocalizer`: a localizer that takes and gives `WireFormat` messages, which the JNI library and the coprocessor program both run. |
| `CoprocessorProtocol.h`, `CoprocessorProgram.h` | The messages between robot code and the [coprocessor program](../using/coprocessor.md), and what the program does with them, apart from the network. |

## Maps

```cpp
// After practice: save what was learned.
const std::string mapText = MapFile::serialize(localizer.exportMap());

// Before a match: load it, with the tags FIXED.
std::string errorMessage;
const std::optional<MapState> map = MapFile::parse(mapText, errorMessage);
Localizer matchLocalizer(configWithTagsFixed, map);
```

## Threads and determinism

The core has no threads of its own; a `Localizer` must be used from one thread at a time. It reads no clock, file or random number and
uses ordered containers only, so the same inputs give the same outputs, bit for bit, on the same build.
