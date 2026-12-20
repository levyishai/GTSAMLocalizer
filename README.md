# FRCGtsamLocalizer

A robot localizer for FRC, built on [GTSAM](https://github.com/borglab/gtsam). It takes the raw AprilTag corners your cameras detect, swerve
odometry and pose resets, and estimates where the robot is, with an honest uncertainty. It can also learn where the tags really are on a
field, and calibrate the cameras and the wheel scale, while the robot drives.

Robot code uses it through a WPILib vendordep: a Java API over a native library, for Windows (simulation and replay) and the RoboRIO,
with GTSAM inside. The core is plain C++ with a simulator and tests.

> **Status: not verified on hardware.** Everything below runs and is tested on a laptop, in simulation. Nothing has run on a RoboRIO or
> SystemCore yet.

## Why

The usual approach feeds each camera's own pose solve into a Kalman-style estimator, with hand-tuned standard deviations per tag. That
loses information and fights you at every step: tags near the image edge are biased by lens distortion, late frames are applied at the
wrong time, one flipped detection can drag the pose, and a slightly wrong field layout can't be fixed by any tuning.

This library works from the corners themselves:

| What | How |
| --- | --- |
| Raw corners, distortion handled inside | Each detected corner is a factor in the graph, projected through the camera's full OpenCV lens model (the 8-coefficient model PhotonVision calibrates). No per-tag tuning. |
| Late frames correct the past | Robot poses live on a 50 Hz time grid in a 2 s window. A frame attaches to the pose at its own capture time, and the smoother carries the correction forward. |
| Bad detections can't drag the pose | Every frame passes a chi-square gate that accounts for the pose's own uncertainty, and every corner has a robust (Huber) loss. |
| The floor is flat | Height, roll and pitch are held near zero, which removes motion the sensors can't see well. |
| Recovers when lost | When the pose is lost (or on request), independent pose candidates that agree with each other rebuild the graph from their time, then replay the last few seconds. Kidnapped starts work. |
| Learns the field and the cameras | Tag poses, camera mounts, intrinsics, camera time offsets and the odometry scale can each be estimated, live, and saved to a map file. |
| Deterministic | The same inputs give the same outputs, bit for bit, so AdvantageKit replay reproduces it. |

## Using it from robot code (Java)

Add `FRCGtsamLocalizer.json` to the robot project's `vendordeps` folder. For now the library is published to the laptop's Maven
repository (`scripts/PublishLocal.ps1`), so the robot project needs `mavenLocal()` in its repositories.

```java
LocalizerConfig config = LocalizerConfig.createFromLayout(AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField));
CameraConfig camera = new CameraConfig();
camera.robotToCamera = ROBOT_TO_FRONT_CAMERA;                 // WPILib's camera frame
camera.setIntrinsics(cameraMatrix, distortionCoefficients);   // PhotonVision's calibration
config.cameras.put(0, camera);

LocalizerRunner runner = new AsyncRunner();                   // or new InlineRunner(), which solves on the calling thread
runner.start(config, savedMapText);                           // "" for no map
FallbackPolicy fallbackPolicy = new FallbackPolicy();
PoseExtrapolator extrapolator = new PoseExtrapolator(1.0);

// Every loop, from the main thread, with the values the robot logged:
CycleBatch batch = new CycleBatch(loopCount, nowSeconds);
for (OdometryStep step : odometrySteps) {
    batch.addOdometry(step);
    extrapolator.addOdometry(step);
}
frames.forEach(batch::addTagFrame);
if (shouldResetPose) {                                        // autonomous start, a heading reset, or after a restart
    batch.addReset(reset);
    extrapolator.addReset(loopCount, reset);                  // poses start from it until a newer result arrives
}
runner.submit(batch);

RunnerStatus status = runner.getStatus();                     // log it: latestResultMessage() is the result's bytes
FallbackDecision decision = fallbackPolicy.update(isLocalizerEnabled, status);
if (decision.shouldRestart())
    runner.start(config, savedMapText);                       // then reset it from the existing estimator's pose
if (decision.isUsingLocalizer())
    extrapolator.getNewestPose(status.latestResult()).ifPresent(this::usePose);
```

At boot, log `LibraryVersion.VERSION` and `Localizer.calculateMapHash(savedMapText)`, so any log can be tied to the exact library and map it
ran with.

- **Runners.** `AsyncRunner` solves on a thread of its own, so the loop never waits: every native call happens on that thread, batches
  are solved in order, a backlogged batch loses its tag frames but never its odometry, and batches waiting too long are reported as a
  stall. `InlineRunner` solves on the calling thread, for a robot whose solves fit in its loop, and for re-solve replay.
- **AdvantageKit.** Which result is finished in a given loop depends on timing, so log the status as an input, the result's bytes
  included, and decode them again in replay (`WireFormat.decodeResult`). The fallback policy decides only from those logged values, so a
  replay makes the same decisions.
- **Fallback.** The localizer drives the robot only while it has no fault, no stall and a pose, and is not LOST, after 25 good loops in a
  row. After a fault the policy asks for a restart, at most twice. Failures never throw: a missing native library or a native fault shows
  in the status.
- **The pose now.** A result from the solver thread is a loop or two old; `PoseExtrapolator` moves it to the newest odometry, or to any
  earlier time, with the logged odometry. After a reset it starts from the reset until a result from the reset's loop or later arrives.
- **Batch files.** `runner.startWritingBatches(path)`, called right after `start`, writes everything the localizer receives, each batch
  before it is processed and flushed at once, for the offline tools. Only a replay calls it.

## Using it from C++

One call per robot loop: everything that arrived during the loop goes in as a batch, and the newest pose comes out.

```cpp
#include <frcgtsamlocalizer/Localizer.h>

using namespace frcgtsamlocalizer;

LocalizerConfig config;
config.tags[8] = {fieldToTag8, 0.1651};                       // the layout: pose and size of each tag
CameraConfig camera;
camera.robotToCamera = robotToFrontCamera;                    // WPILib's camera frame, like robot code
camera.intrinsics = CameraModel::createIntrinsics(cameraMatrix, distortionCoefficients);  // PhotonVision's calibration
config.cameras[0] = camera;

Localizer localizer(config);

// Every loop:
CycleBatch batch;
batch.cycleID = loopCount;
batch.cycleTimeSeconds = nowSeconds;
batch.odometry = odometryStepsSinceLastLoop;                 // pose deltas with 6 standard deviations, back to back
batch.tagFrames = framesSinceLastLoop;                       // camera ID, capture time, tag IDs and their 4 corners in pixels
batch.poseCandidates = photonVisionPoseSolves;               // used only to recover when lost
if (autonomousJustStarted)
    batch.resets.push_back({nowSeconds, startingPose, startingStandardDeviations});

const CycleResult result = localizer.process(batch);
if (result.hasPose)
    use(result.fieldToRobot, result.fieldXStandardDeviationMeters, result.health);
```

The result also has the 6x6 covariance, a report on every frame (accepted, or why it was rejected), reinit events with their evidence,
counts of dropped inputs, and the health: OK, DEGRADED (no accepted frame for a while) or LOST. No exception ever leaves the library: an
internal failure puts it in FAULT, and the result says so.

## Learning the field and the cameras

Every quantity the library can estimate has its own switch, FIXED (a known constant, the default) or ESTIMATE (a variable with a prior):
tag poses, and per camera its mount, intrinsics and time offset, plus the odometry scale.

| Mode | Setting | When |
| --- | --- | --- |
| MATCH | Tags FIXED, with a learned map loaded | Matches. Nothing can move the map. |
| LEARN | `TagEstimationConfig::createLearn()`: priors of 2 cm and 1.5° | A field whose layout is close to right. |
| LEARN-FULL | `TagEstimationConfig::createLearnFull()`: priors of 10 cm and 5°, tag heights and tilts learned too | A new field. Needs calibrated, FIXED camera mounts and intrinsics. |

Something has to pin the whole map, since the cameras only see tags relative to each other and to the robot. That is the **gauge**:

- **AVERAGE** (the default): every tag keeps a prior at its layout pose, so the map is pinned by their average. One badly mounted tag
  barely moves anything.
- **REFERENCE_TAG**: one tag is held at its layout (or tape-measured) pose. Use it only for a tag you trust: half a degree of error in that
  one tag turns the whole map, about 7 cm at 8 m.

A learned map carries over from practice into matches:

```cpp
// After practice: save what was learned.
const std::string mapText = MapFile::serialize(localizer.exportMap());

// Before a match: load it with the tags FIXED.
std::string errorMessage;
const std::optional<MapState> map = MapFile::parse(mapText, errorMessage);
Localizer matchLocalizer(configWithTagsFixed, map);
```

The library never touches files: robot code reads and writes them, and logs the map text it loaded, so a replay loads the same map.
`MapFile::exportLayoutJson` writes the learned tags as a WPILib `AprilTagFieldLayout` JSON, and `MapFile::exportCalibrationJson` writes
every quantity with its start value, estimate, standard deviation and whether the data actually pinned it down, for a person to review.
Learning can also be frozen mid-run (`CycleBatch::shouldFreezeMap`), keeping the pose.

When anything is estimated, the results carry an estimation report once a second: each quantity's value, its standard deviations next
to its prior's, and whether the data tightened it, plus how each tag was seen (frames, distance and angle range, pixel error).

## Performance

Measured on a laptop core (Windows, MSVC, simulated 4-camera rigs at 75 and 175 frames a second), per robot loop:

| Mode | Mean | 99th percentile | Worst |
| --- | --- | --- | --- |
| Tags fixed (MATCH) | 0.18 to 0.24 ms | under 0.5 ms | 4.4 ms |
| One camera's mount and time offset estimated | 0.46 ms | 4.3 ms | 6.5 ms |
| LEARN-FULL, all 32 tags | 4.6 to 7.1 ms | 50 to 66 ms | about 150 ms |

Live learning is expensive: estimated tags tie the whole graph together, so the smoother updates only every 0.1 s
(`estimationUpdateIntervalSeconds`), and each update takes about 20 ms on average and up to about 150 ms. SystemCore will be slower than a
laptop. Live learning is meant for practice, `AsyncRunner` keeps it off the robot's loop, and making it faster is planned work.

## Platforms

| Platform | What | Tested |
| --- | --- | --- |
| Windows x64 | The JNI library, for simulation and replay | Every test, C++ and Java |
| RoboRIO (2026) | The JNI library, built with WPILib's GCC 12.1 toolchain. It exports only its JNI functions and needs no newer glibc or libstdc++ than the RoboRIO's | The C++ tests, under qemu as a Cortex-A9 |
| Linux ARM64 | The core, for a coprocessor and as a rehearsal for SystemCore | Every C++ test, on an ARM64 machine, in the checked build |

## Repository layout

| Folder | Contents |
| --- | --- |
| `core/` | The C++17 solver. Depends on GTSAM and Eigen only, with no WPILib, so the tests, the offline tools and an optional coprocessor program run it without robot code. It also has the binary format (`WireFormat`) that carries configs, batches and results to and from Java, in batch files and to a coprocessor. |
| `simulator/` | A synthetic robot, cameras and field with known errors, for the scenario tests. Its camera model is written separately from the core's, so a convention mistake in one cannot hide behind the same mistake in the other. |
| `jni/` | The JNI glue, with no logic: byte arrays in and out. |
| `java/` | The Java API (`com.levyishai.frcgtsamlocalizer`), its tests, and the Gradle build that publishes the vendordep. |
| `scripts/` | `PublishLocal.ps1`, and the check of the Linux JNI library. |
| `tools/` | Arrives in a later stage: offline calibration tools that run as standalone programs. |

## Building and testing

Windows, with Visual Studio Build Tools 2022, CMake 3.24 or newer, and WPILib 2026 (its JDK and RoboRIO toolchain). The first configure
downloads GTSAM and GoogleTest.

```
cmake --preset msvc
cmake --build --preset msvc-release
ctest --preset msvc-release
cd java
gradlew test
```

The Java tests run after the C++ ones, which write a simulator run that the Java tests replay through JNI. `scripts/PublishLocal.ps1`
also cross-builds the RoboRIO library (the `roborio-windows` preset) and publishes everything to the local Maven repository.

The `msvc-asan` preset builds and runs everything under AddressSanitizer, and `msvc-checked` with assertions on and every Eigen value that
was never set starting as NaN, which turns a read of one into a test failure (a default-constructed `gtsam::Point3` is not a zero).

The tests are built to fail when something breaks: the simulator injects known errors (wrong tag positions, a wrong mount, a clock offset,
a wheel radius error, flipped detections, wrong resets, kidnapped starts) and the tests check the localizer recovers them, against limits
set from requirements. To check your own cameras, put them in `simulator/data/local/camera-rig.csv`, in the format of
`simulator/data/generic-camera-rig.csv`. That folder is not committed, and a test uses it when it exists.

## Determinism

The core reads no clock, file or random number, uses ordered containers only, and is built single-threaded (no TBB, no Eigen
parallelism), so the same inputs give the same outputs bit for bit, run after run. A test checks that the results do not move with the
heap's layout or with what was left on the stack. Different builds can differ in the last bits: x86 and ARM, and even two Windows
binaries, since each keeps its own compiled copy of inline functions. Through JNI the results match the C++ test programs' to rounding.

## Dependencies

| Dependency | License | Use |
| --- | --- | --- |
| GTSAM 4.3.0 | Simplified BSD (bundles Eigen 3.4, MPL2) | The solver |
| GoogleTest 1.17.0 | BSD-3-Clause | Tests only |
| JNI headers, from the JDK | GPL 2 with the Classpath Exception | Building the JNI library; `jni/include-linux/jni_md.h` is our own |
| WPILib 2026 | BSD | The Java API's geometry types, provided by the robot project |
| JUnit 5.10 | EPL 2.0 | Java tests only |

`simulator/data/2026-rebuilt-welded.csv` is converted from WPILib's 2026 field layout (BSD license, FIRST and WPILib contributors).
