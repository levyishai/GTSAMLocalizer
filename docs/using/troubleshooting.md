# Troubleshooting

Most problems show in two places: the runner's status (`runner.getStatus()`), and each result's frame reports, which say for every
frame whether it was accepted and, if not, why. Log both.

## The localizer does not start

**The status has `NATIVE_LIBRARY_UNAVAILABLE`.** The native library is missing, cannot load on this platform, or has another version
than the Java library; the fault message says which. A version mismatch means stale native files: run a clean build
(`gradlew clean build`) and check that `vendordeps/GTSAMLocalizer.json` has the version you expect. The native library ships for
the platforms on the [installation](../getting-started/installation.md#requirements) page.

**The status has `CREATE_FAILED`.** The config cannot make a localizer, for example a camera without a calibration or a standard
deviation of zero for something estimated, or a map text holds values the localizer cannot use, such as a tag with an invalid pose.
The fault message names the problem. A restart with the same config and map cannot fix it. The localizer is created with the first batch, so
the status right after `start` does not show it yet.

**The status has `NATIVE_CALL_FAILED` or `UNEXPECTED_EXCEPTION`.** The solver failed, or a config or batch could not be handed to it. Start
the runner again, with a reset. It should not happen: please [report it](#something-else) with the fault message.

**A map text seems to be ignored.** One that cannot be read is not a fault: the localizer starts from the config alone, and
`runner.getWarnings()` says why. It returns a `CompletableFuture`: once after `start`, log what it gives with `thenAccept`, and never wait for
it on the robot loop's thread.

**With `GTSAMCoprocessorRunner`,** the faults and the stall each have their own cause: see
[when something goes wrong](coprocessor.md#when-something-goes-wrong).

## No pose, or LOST at startup

The localizer needs a first pose: a `PoseReset`, or pose candidates that agree (see [recovery](health-and-fallback.md#recovery)). Until
then every frame is `REJECTED_NOT_INITIALIZED` and the health is LOST. Submit a reset at the start of autonomous, or pass the cameras'
solves as candidates. Those of one tag alone cannot give a first pose (see [what a candidate needs](cameras.md#pose-candidates)).

A reset the localizer cannot use is dropped, and `result.inputProblemCounts().resets()` counts it: one with a standard deviation of zero
(all six must be above zero, also those of z, roll and pitch), or with a time that is older than the odometry the localizer keeps or more
than half a second ahead of it, such as a time that is not in FPGA seconds.

## Frames are rejected

| Frame decision | Usual cause | Fix |
| --- | --- | --- |
| `REJECTED_CHI_SQUARE`, from one camera | Its mount or its calibration is wrong, or the calibration is for another resolution. | [Calibrate the mount](../calibration/calibrating-a-robot.md); recalibrate the lens at the resolution the camera runs. |
| `REJECTED_CHI_SQUARE`, from every camera | The pose is wrong (a bad reset that claims too much), or the field's tags are far from the layout. | Give resets honest standard deviations; [learn the field](learning.md). |
| `REJECTED_CHI_SQUARE`, mostly while the robot turns fast | The camera's timing. A constant time offset shifts the pose the same way in every turn of one direction; timestamps that scatter from frame to frame reject frames in turns both ways. | Measure the camera's time offset first, then set [`captureTimeStandardDeviationSeconds`](cameras.md#time) to the scatter. |
| `REJECTED_CHI_SQUARE`, mostly on ramps and bumps or when the robot is pushed | The gyro's pitch or roll has the wrong sign, the two are swapped, or they are not passed. | [Check the signs](odometry.md#ramps-and-bumps). |
| `REJECTED_TOO_NEW` | The frame's time is ahead of the odometry by more than 0.1 s: its timestamp is not in FPGA time. | Check PhotonVision's time sync; use `result.getTimestampSeconds()`. |
| `REJECTED_TOO_OLD` | The frame was captured before the smoother's window (2 s), or before the odometry history. | Check the camera's timestamps and the robot's loop timing. |
| `REJECTED_UNKNOWN_CAMERA` | The frame's camera ID is not in `config.cameras`: another ID, or a camera that reported its calibration only after the localizer started. | Use the same ID in both; [start the localizer again](cameras.md) once a late camera reports its calibration. |
| `REJECTED_NO_KNOWN_TAGS` | None of the frame's tags is in the layout. | Check the field layout and the tag family. |
| `REJECTED_OUT_OF_VIEW` | The estimate puts a corner behind the camera or beyond what its lens model describes: usually a mount pointing the wrong way. | Check `robotToCamera`'s rotation. |
| `REJECTED_INVALID` | Not reported: a frame with invalid values is dropped before the gate, without a report. | See [inputs are dropped](#inputs-are-dropped). |

## The pose is off

**It jumps or drifts on ramps and bumps, and is fine on flat floor.** The gyro's pitch and roll tilt the cameras with the robot, and with a
wrong sign they tilt them the other way. [Check the signs](odometry.md#ramps-and-bumps).

**It shifts when one camera sees a tag.** That camera's mount is slightly wrong: calibrate it.

**It is off by a few centimeters everywhere on a real field, the same way.** The field's tags are not where the layout says. Learn the
field; with the average gauge, the learned map follows the layout's average, so measure one tag and use it as the reference for the
best result (see [gauges](learning.md#gauges)).

**It trembles by a few centimeters while the robot drives.** Each frame pulls the pose a little differently. Say how much a whole tag may
be shifted ([pixel noise](cameras.md#pixel-noise)) and how much the timestamps scatter ([time](cameras.md#time)).

**It drifts between frames, or lags in turns.** The odometry's standard deviations are too small, so the cameras cannot correct it, or
the wheel scale is off. Calibrate the [wheel scale](../calibration/calibrating-a-robot.md#the-wheel-scale) and the
[odometry noise](../calibration/calibrating-a-robot.md#the-odometry-noise).

**It lags in turns while one camera sees tags.** That camera's clock is off: measure its time offset with the calibrator.

**It jumps back to the right place again and again while driving fast.** Each jump is a recovery, listed in `reinitEvents`. Many of them
usually mean that the frames' times are far off, by some 50 ms or more: check the cameras' time sync and
[time offsets](cameras.md#time).

**It stays wrong and never recovers.** The localizer gets no [pose candidates](cameras.md#pose-candidates), or none it can trust.

## The runner falls behind

**`OVERLOADED` or `STALLED`.** The solver cannot keep up, so the runner drops whole batches or a batch waits too long. Learning is the usual
cause: estimated tags make every update far more expensive. Keep the tags `FIXED` with a learned layout in matches; while learning, a longer
`estimationUpdateIntervalSeconds` updates less often. `status.meanSolveTimeSeconds()` and `p99SolveTimeSeconds()` show the cost, and
[`gtsamcalibrator benchmark`](../calibration/gtsamcalibrator.md#benchmark) measures it on a log.

## Inputs are dropped

`result.inputProblemCounts()` counts every input the localizer dropped, by kind: odometry steps that overlap or go back in time, resets
and candidates that are not real poses, frames with invalid corners, tags not in the layout, odometry gaps it bridged, and clock jumps.
A steady count points at the code that builds that input. A frame with a corner that is not a finite number, or one that repeats a
tag, is dropped before the gate and has no frame report; `inputProblemCounts().tagFrames()` counts it.

## Something else

Ask, or report a bug, in the [repository's issues](https://github.com/levyishai/GTSAMLocalizer/issues). A batch file or a log in which it
happens helps the most, with the library's version (`GTSAMLocalizerVersion.VERSION`).
