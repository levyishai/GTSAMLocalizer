# GTSAMLocalizer

A robot localizer for FRC, built on [GTSAM](https://github.com/borglab/gtsam). It takes the raw AprilTag corners your cameras detect, swerve
odometry and pose resets, and estimates where the robot is, with an honest uncertainty. It can also learn where the tags really are on a
field, and calibrate the cameras and the wheel scale, while the robot drives.

Robot code uses it through a WPILib vendordep: a Java API over a native library, for Windows (simulation and replay) and the RoboRIO,
with GTSAM inside. The core is plain C++ with a simulator and tests.

> **Status: in development, not verified on hardware.** Everything below is tested in simulation: on Windows, on ARM64 Linux, and as RoboRIO
> code under emulation. Nothing has run on a real RoboRIO or SystemCore yet.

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

## Installation

Install the vendordep in your robot project from this address, in VS Code with **WPILib: Manage Vendor Libraries**, then
**Install new library (online)**:

```
https://levyishai.github.io/GTSAMLocalizer/GTSAMLocalizer.json
```

That file is the newest full release. The vendordep holds the Java library and the native library for Windows (simulation and replay) and
the RoboRIO.

Versions are `<year>.<minor>.<patch>`, the year being the FRC season's WPILib (26 for 2026), as in `26.0.2`, and pre-releases add
`-alpha-<n>`, `-beta-<n>` or `-rc-<n>`, as in `27.0.0-beta-1`. Every version's own file is at
`https://levyishai.github.io/GTSAMLocalizer/vendordeps/GTSAMLocalizer-<version>.json`, and on its GitHub release. A full release checks
for updates at its year's newest full release (`vendordeps/<year>/GTSAMLocalizer.json`); a pre-release at its year's newest version of any
kind (`vendordeps/<year>/GTSAMLocalizer-prerelease.json`), so a team on a beta is offered the next beta and then the full release. No
vendordep offers another year's version, which needs that year's WPILib.

To use a version you built yourself (see [Building and testing](#building-and-testing)), run `scripts/PublishLocal.ps1`, which publishes
it to your local Maven repository (`~/.m2`); copy `java/build/vendordep/GTSAMLocalizer.json` into the robot project's `vendordeps` folder
and add `mavenLocal()` to the repositories in its `build.gradle`.

### Releasing (for maintainers)

Raise the version in `version.txt` (a new season starts a new year: `27.0.0-alpha-1`, with WPILib 2027 in `java/build.gradle`), merge
to `main`, and push the tag `v<version>` on that commit, for example `git tag v26.0.1` and `git push origin v26.0.1`. CI builds and tests
every platform, publishes the Maven repository and the vendordeps to the `gh-pages` branch (GitHub Pages), and makes a GitHub release,
marked as a pre-release for `-alpha`, `-beta` and `-rc`. A published version never changes: a tag whose version is already published
fails, and release tags cannot be moved or deleted. Every pull request runs the same publishing as a dry run and keeps the site it would
publish as the `site-preview` artifact.

Each release lists the SHA-256 sums of its files, and GitHub attests that this repository's workflow built them, the jar and the native
zips: `gh attestation verify <file> -R levyishai/GTSAMLocalizer` checks a downloaded file. The calibrator is not code-signed, so Windows
may warn before running it the first time.

## Using it from robot code (Java)

Every robot loop, you give the localizer a batch with everything that happened since the previous loop, and read back its newest result.

```java
// Once, at startup
GTSAMLocalizerConfig config = GTSAMLocalizerConfig.createFromLayout(AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField));
CameraConfig frontCamera = new CameraConfig();
frontCamera.robotToCamera = ROBOT_TO_FRONT_CAMERA;                  // in WPILib's camera frame
frontCamera.setIntrinsics(cameraMatrix, distortionCoefficients);   // PhotonVision's calibration, at the resolution you run
config.cameras.put(FRONT_CAMERA_ID, frontCamera);

GTSAMLocalizerRunner runner = new GTSAMAsyncRunner();              // or GTSAMInlineRunner, which solves on the calling thread
runner.start(config, savedMapText);                                // "" to start without a saved map
GTSAMFallbackPolicy fallbackPolicy = new GTSAMFallbackPolicy();
GTSAMSmartPoseProvider poseProvider = new GTSAMSmartPoseProvider(1.0);

// Every loop, on the main thread
GTSAMCycleBatch batch = new GTSAMCycleBatch(loopCount, Timer.getFPGATimestamp());
for (OdometryStep step : odometryStepsSinceLastLoop) {
    batch.addOdometry(step);
    poseProvider.addOdometry(step);
}
tagFramesSinceLastLoop.forEach(batch::addTagFrame);
if (poseReset != null) {                                           // the autonomous starting pose, a driver's reset, or after a restart
    batch.addReset(poseReset);
    poseProvider.addReset(loopCount, poseReset);
}
runner.submit(batch);

RunnerStatus status = runner.getStatus();
FallbackDecision decision = fallbackPolicy.update(isLocalizerAllowed, status);
if (decision.shouldRestart())
    runner.start(config, savedMapText);                            // then submit a reset from your other pose source
Pose2d pose = decision.isUsingLocalizer()
        ? poseProvider.getNewestPose(status.latestResult()).map(Pose3d::toPose2d).orElse(otherSourcePose)
        : otherSourcePose;
```

**Inputs.** All times are seconds on the robot clock (the FPGA timestamp, which PhotonVision's capture times already use).

- `OdometryStep`: how the robot moved, in its own frame, between two times, with 6 standard deviations. Each step should start where the
  previous one ended; the differences between consecutive wheel odometry poses work.
- `TagFrame`: one camera frame: the camera's ID in the config, its capture time, and each detected tag's ID with its 4 corners in pixels,
  exactly as PhotonVision reports them (`PhotonTrackedTarget.getDetectedCorners()`). The library uses the raw corners, not pose solves.
- `PoseReset`: a pose you know, such as the autonomous starting pose, with its standard deviations. History before it is discarded.
- `PoseCandidate` (optional): pose solves from the cameras, such as PhotonVision's multi-tag result. They are used only to recover when the
  localizer is lost, never to correct it.

**Runners.** `GTSAMAsyncRunner` solves on a thread of its own, so the robot loop never waits. Every native call happens on that thread,
batches are solved in order, a backlogged batch loses its tag frames but never its odometry, and batches waiting too long are reported as
a stall. `GTSAMInlineRunner` solves on the calling thread, for robots whose solves fit in their loop, and for re-solving logs. Neither
throws: a missing native library or a native fault shows in the status.

**Fallback.** Keep another pose source running, such as WPILib's `SwerveDrivePoseEstimator`. `GTSAMFallbackPolicy` decides each loop
which one to use: the localizer, while it has a pose, is not LOST, and has no fault, stall or overload, once that has held for 25 loops in
a row (the default). Passing `false` as its first argument always selects the other source, for example from a switch on a dashboard. After a fault
it asks for a restart, at most twice per program run (the default); after a restart, submit a reset from the other source's pose.

**The pose now.** With `GTSAMAsyncRunner`, the newest result is a loop or more old by the time you read it, and the robot has kept moving.
`GTSAMSmartPoseProvider` applies the odometry since the result's time, so `getNewestPose` gives the pose at the newest odometry, and
`getPoseAt` at any recent time, for example when a camera frame was captured. After a reset, poses start from the reset until a result
that includes it arrives.

**AdvantageKit.** Which result is ready in a given loop depends on timing, so log `RunnerStatus` as an input, including
`latestResultMessage()`, the result's bytes, and decode them in replay with `WireFormat.decodeResult`. `GTSAMFallbackPolicy` and
`GTSAMSmartPoseProvider` work only from logged values, so a replay makes the same decisions and gives the same poses.

**Reproducing a run.** At startup, log `GTSAMLocalizerVersion.VERSION` and `GTSAMLocalizer.calculateMapHash(savedMapText)`, so every log
can be tied to the library and map it ran with. In replay, `runner.startWritingBatches(path)`, called right after `start`, writes every
batch the localizer receives to a file, in the order received and before solving it, so a crash still leaves the file complete up to it.
The C++ `BatchFile` reads these files.

## Using it from C++

One call per robot loop: everything that arrived during the loop goes in as a batch, and the newest pose comes out.

```cpp
#include <gtsamlocalizer/Localizer.h>

using namespace gtsamlocalizer;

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

From Java, set `config.tagEstimation = TagEstimationConfig.createLearn()` before `start`; `runner.exportMap()` returns the map text (as a
`CompletableFuture`, since the solver thread produces it), and `runner.start(config, mapText)` loads it.

The library never reads or writes map files itself: robot code does, and logs the map text it loaded, so a replay loads the same map.
`MapFile::exportLayoutJson` writes the learned tags as a WPILib `AprilTagFieldLayout` JSON, and `MapFile::exportCalibrationJson` writes
every quantity with its start value, estimate, standard deviation and whether the data actually pinned it down, for a person to review.
Learning can also be frozen mid-run (`CycleBatch::shouldFreezeMap`), keeping the pose.

When anything is estimated, the results carry an estimation report once a second: each quantity's value, its standard deviations next
to its prior's, and whether the data tightened it, plus how each tag was seen (frames, distance and angle range, pixel error).

## Performance

Measured on one core of an Intel Core Ultra 7 155H laptop (Windows, MSVC, simulated 4-camera rigs at 75 and 175 frames a second), per
robot loop:

| Mode | Mean | 99th percentile | Worst |
| --- | --- | --- | --- |
| Tags fixed (MATCH) | 0.18 to 0.24 ms | under 0.5 ms | 4.4 ms |
| One camera's mount and time offset estimated | 0.46 ms | 4.3 ms | 6.5 ms |
| LEARN-FULL, all 32 tags | 4.6 to 7.1 ms | 50 to 66 ms | about 150 ms |

Live learning is expensive: estimated tags tie the whole graph together, so the smoother updates only every 0.1 s
(`estimationUpdateIntervalSeconds`), and each update takes about 20 ms on average and up to about 150 ms. Robot controllers are slower
than a laptop. Live learning is meant for practice, `GTSAMAsyncRunner` keeps it off the robot loop, and speeding it up is planned.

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
| `java/` | The Java API (`com.levyishai.gtsamlocalizer`), its tests, and the Gradle build that publishes the vendordep. |
| `scripts/` | `PublishLocal.ps1`, and the check of the Linux JNI library. |

Planned: offline calibration tools as standalone programs reading batch files, an optional coprocessor program, and SystemCore support.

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
| JNI headers, from the JDK | GPL 2 with the Classpath Exception | Building the JNI library; `jni/include-linux/jni_md.h` is written for this project |
| WPILib 2026 | BSD | The Java API's geometry types, provided by the robot project |
| JUnit 5.10 | EPL 2.0 | Java tests only |

`simulator/data/2026-rebuilt-welded.csv` is converted from WPILib's 2026 field layout (BSD license, FIRST and WPILib contributors).
The notices of everything the shipped native library has compiled in are in [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md), which ships
in the jar and in every native zip.

## License

GTSAMLocalizer is under the BSD 3-Clause License: see [LICENSE](LICENSE). It is the license of WPILib and of GTSAM, so a robot project
that uses them can use this library on the same terms.
