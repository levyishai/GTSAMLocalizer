# Logging and replay

The localizer is deterministic: it reads no clock, file or random number, so the same inputs give the same outputs, bit for bit, on
the same build. With AdvantageKit, that makes a match replayable exactly, and lets a log be solved again with other settings.

## What to log

At startup, log what ties a log to the library and map it ran with:

```java
Logger.recordMetadata("GTSAMLocalizerVersion", GTSAMLocalizerVersion.VERSION);
Logger.recordMetadata("GTSAMLocalizerMapHash", GTSAMLocalizer.calculateMapHash(mapText));
```

Then, every loop:

- **The inputs the batch is built from**, as AdvantageKit inputs: the module positions and gyro samples, each camera's frames and
  calibration. Robot code rebuilds the batch from them, in a real run and in a replay alike.
- **The runner's status**, as an input too, with the newest result's bytes (`status.latestResultMessage()`). Which result is ready in
  a given loop depends on the solver's timing, so in a replay it is read from the log, not recomputed:

```java
GTSAMLocalizerResult result = WireFormat.decodeResult(loggedResultMessage);
```

`GTSAMFallbackPolicy` and `GTSAMSmartPoseProvider` decide only from the values they are given, so a replay that feeds them the logged
status makes the same decisions and gives the same poses on the same loops.

The usual shape is an AdvantageKit IO layer: the real IO submits the batch and reads the status, the replay IO submits nothing, and the
code above it sees the logged status either way. The [AdvantageKit example](../getting-started/examples.md#advantagekit) is a complete one.

## Viewing it in AdvantageScope

Log the localizer's pose as an output, next to the pose of any other estimator the robot runs, and AdvantageScope's 3D field draws each
as a ghost over the robot:

```java
Logger.recordOutput("Localizer/Pose", result.fieldToRobot().toPose2d());
```

The learned map's tag poses, from the result's estimation report, can be logged as a `Pose3d[]` and drawn as axes or AprilTags.

<figure>
<video autoplay loop muted playsinline src="../../media/advantagescope-comparison.mp4"></video>
<figcaption>AdvantageScope's 3D field replaying a 90-second run in PhotonVision's simulation, at three times real speed, with the
learned tag poses drawn as axes, on a field whose
tags are off the official layout (the run in the <a href="../../results/simulation/#against-wpilibs-estimator">simulation results</a>).
GTSAMLocalizer's pose stays on the robot; WPILib's estimator, fed with PhotonVision's pose solves, drifts off it.</figcaption>
</figure>

## Two ways to replay

**Replaying the logged results.** The default: the logged status is used as it is, and the robot code around the localizer replays
exactly as it ran. Use it to debug robot code. It is exact.

**Solving again.** In a replay, a `GTSAMInlineRunner` can solve the logged batches again, with the same or other settings, next to the
logged results. Log its results under another name and compare them in AdvantageScope. Use it to try a setting, a learned map or a
calibration on a real match before deploying it. It is close, not identical: a computer's build of the library differs from the
robot's in the last bits (x86 and ARM, and even two Windows builds, each with its own compiled copy of inline functions), and an
asynchronous runner on a loaded robot may have dropped frames from a late batch that a replay solves.

## Batch files

`runner.startWritingBatches(path)`, called right after `start`, writes every batch the localizer receives to a file, in order and before
solving it, so a crash still leaves the file complete up to it. The file starts with the config and the map, so it holds everything the
localizer saw.

What a file holds:

| Part | What is in it |
| --- | --- |
| The config | Every setting the localizer was created with, including the swerve module locations when they are set. |
| The map | The saved map the localizer started from, if any. |
| Each batch's odometry steps | The motion and its standard deviations, which the localizer solves with, and what it does not use: the [quality signals](odometry.md#the-step-builder) and the [raw readings](odometry.md#the-raw-readings) of the gyro and of each module. |
| Each batch's other inputs | The tag frames with every corner, the pose candidates, the resets and the requests. |

A file written by an earlier release still reads: what it does not hold, such as the raw readings, is unknown.

The raw readings are enough to build the odometry steps again. `gtsamcalibrator` does so with `--rebuild-odometry`, with the step
builder the robot code runs and any of its settings, so a recorded match can be solved with a step builder option it was not driven
with; see [building the odometry steps again](../calibration/gtsamcalibrator.md#building-the-odometry-steps-again).

Batch files are what [`gtsamcalibrator`](../calibration/gtsamcalibrator.md) reads. A runner on the robot can write them, but writing
them from a replay that solves again is the better way: the robot program stays unchanged, and nothing writes to the robot's disk
during a match. `gtsamcalibrator inspect` lists what a file holds. The C++ `BatchFile` reads them too.

> [!NOTE]
> A replay must run with the constants the log was recorded with, such as the camera mounts and the odometry settings, since the
> batches are rebuilt from the logged inputs by the replaying code.
