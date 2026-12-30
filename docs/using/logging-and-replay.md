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
- **The runner's status**, as an input too. Which result is ready in a given loop depends on the solver's timing, so in a replay it
  is read from the log, not recomputed.

`RunnerStatus` is a WPILib protobuf type that holds the newest result with everything in it, so the whole status is one field of the
inputs:

```java
@AutoLog
public static class LocalizerIOInputs {
    public RunnerStatus status = RunnerStatus.EMPTY;
    /** The map the localizer started from. */
    public String mapText = "";
}
```

The real IO fills it with `inputs.status = runner.getStatus()`, and the code above the IO reads `inputs.status.latestResult()` and
passes `inputs.status` to the fallback policy, in a real run and in a replay alike. Three things to know:

- The field starts as `RunnerStatus.EMPTY`, never as null: AdvantageKit finds the protobuf type from the field's value.
- AdvantageKit warns when a protobuf type is logged for the first time while the robot is enabled, because that first value takes
  longer. Process the inputs from the first loop on, as an IO layer does, and the first status is logged while the robot is disabled.
- The map file is read from the disk when the localizer starts, so its text is an input of its own, as are the runner's warnings:
  a replay then needs no file.

The status also says whether the batch submitted last was dropped, or lost its tag frames (`wasLatestBatchDropped()` and
`wasLatestVisionDropped()`), so the log holds what `submit` returned without another input. A whole batch is dropped in four cases:

- **`GTSAMAsyncRunner`'s queue is full.** The runner keeps the batch's reset, with its own time, and its reinitialization request
  and map freeze, and adds them to the next batch it takes, so robot code resends nothing. A reset given later replaces the kept one,
  as it would had no batch been dropped. The dropped odometry and frames are lost; the localizer bridges the gap in the odometry and
  counts it.
- **The batch cannot be encoded.** Nothing of it is kept, and the status reports a fault.
- **`GTSAMCoprocessorRunner` has no session**: before the first `start`, or after the session was lost, which the status reports as
  a fault. No batch is taken until robot code starts the localizer again, with a reset of its own.
- **The runner is closed.**

`GTSAMFallbackPolicy` and `GTSAMSmartPoseProvider` decide only from the values they are given, so a replay that feeds them the logged
status makes the same decisions and gives the same poses on the same loops.

The usual shape is an AdvantageKit IO layer: the real IO submits the batch and reads the status, the replay IO submits nothing, and the
code above it sees the logged status either way. The [AdvantageKit example](../getting-started/examples.md#advantagekit) is a complete one.

A status is about 0.7 kB in the log in a typical loop, and several kB in the loops whose result carries an estimation report; packing
one takes about a microsecond on a desktop computer.

`GTSAMLocalizerResult` is a protobuf type as well. It is a record, which AdvantageKit logs in another way, so to log one on its own,
pass the type: `Logger.recordOutput("Localizer/Result", GTSAMLocalizerResult.proto, result)`. Without AdvantageKit, WPILib's own
protobuf log entries and NetworkTables publishers take `RunnerStatus.proto` and `GTSAMLocalizerResult.proto` the same way.

## Viewing it in AdvantageScope

AdvantageKit writes the status's protobuf schema into the log, and AdvantageScope reads the status with it, so the status opens in
the sidebar into its fields: the result's pose, health and standard deviations, each frame report, the solve times and the faults.
Where an enum shows as a number, `gtsamlocalizer.proto`, in the library's jar and repository, lists the numbers: the binary format's
code plus one.

Log the localizer's pose as an output, next to the pose of any other estimator the robot runs, and AdvantageScope's 3D field draws each
as a ghost over the robot:

```java
poseProvider.getNewestPose(result).ifPresent(pose -> Logger.recordOutput("Localizer/Pose", pose.toPose2d()));
```

The learned map's tag poses, from the result's estimation report, can be logged as a `Pose3d[]` and drawn as axes or AprilTags; the
AdvantageKit and advanced examples do. Log the pose that `GTSAMSmartPoseProvider` brings forward to the newest odometry, as above, not
the result's own, which is a loop or more old and trails the other estimator's in every turn.

<figure>
<video controls autoplay loop muted playsinline src="../../media/advantagescope-comparison.mp4"></video>
<figcaption>AdvantageScope's 3D field replaying a 90-second run in PhotonVision's simulation, at three times real speed, with the
learned tag poses drawn as axes, on a field whose
tags are off the official layout (the run in the <a href="../../results/simulation/#against-wpilibs-estimator">simulation results</a>).
GTSAMLocalizer's pose stays on the robot; WPILib's estimator, fed with PhotonVision's pose solves, drifts off it.</figcaption>
</figure>

## Two ways to replay

**Replaying the logged results.** The default: the logged status is used as it is, and the robot code around the localizer replays
as it ran. Use it to debug robot code. A status read back from the log is the logged one bit for bit, the poses in its result included.
What robot code computes from logged angles can differ in the last digits, about 1e-15: WPILib 2027's `Rotation2d` keeps an angle's
cosine and sine, not the angle, so an angle read back from a log is not always the same to the last bit.

**Solving again.** In a replay, a `GTSAMInlineRunner` can solve the logged batches again, with the same or other settings, next to the
logged results. Log its results under another name and compare them in AdvantageScope. Use it to try a setting, a learned map or a
calibration on a real match before deploying it. It is close, not identical: a computer's build of the library differs from the
robot's in the last bits (x86 and ARM, and even two Windows builds, each with its own compiled copy of inline functions), the logged
angles can too, as above, and an asynchronous runner on a loaded robot may have dropped a late batch, or its frames, that a replay solves.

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

A file written by 26.0.0-alpha-1 or later still reads: what it does not hold, such as the raw readings, is unknown.

Batch files are what [`gtsamcalibrator`](../calibration/gtsamcalibrator.md) reads. A runner on the robot can write them, but writing
them from a replay that solves again is the better way: the robot program stays unchanged, and nothing writes to the robot's disk
during a match. `gtsamcalibrator inspect` lists what a file holds. The C++ `BatchFile` reads them too.

> [!NOTE]
> A replay must run with the constants the log was recorded with, such as the camera mounts and the odometry settings, since the
> batches are rebuilt from the logged inputs by the replaying code.
