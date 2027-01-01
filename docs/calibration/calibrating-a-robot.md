# Calibrating a robot

A robot's own numbers are rarely exact: camera mounts measured from CAD are a centimeter and a degree or two off, camera clocks run a few
milliseconds late, and a wheel's real radius differs from its nominal one. `gtsamcalibrator` measures them from a log, with the same
localizer the robot runs, and checks every result on data it was not fitted on. It changes nothing in robot code: it prints the values,
ready to paste.

## Before you start

1. **Download `gtsamcalibrator`** from the [releases page](https://github.com/levyishai/GTSAMLocalizer/releases): the `.exe` for
   Windows, or the `.tar.gz` for Linux or macOS, which holds the program and its licenses.
    - It is not code-signed, so Windows and macOS may warn the first time. On macOS,
      `xattr -d com.apple.quarantine gtsamcalibrator` lets a downloaded copy run.
    - To verify it: the release lists each file's SHA-256 sum, and `gh attestation verify <file> -R levyishai/GTSAMLocalizer` checks
      that this repository's CI built it.
    - `gtsamcalibrator gui` shows every command below as a form, [in the browser](gtsamcalibrator.md#in-the-browser), with the
      command line each run uses. On Windows, opening the program from File Explorer does the same.
    - If Windows says that `MSVCP140.dll` or `VCRUNTIME140.dll` is missing, install Microsoft's Visual C++ Redistributable for x64.
2. **Build the odometry steps with [`GTSAMOdometryStepBuilder`](../using/odometry.md#the-step-builder)**, or fill the steps' quality
   signals yourself: the calibrations that use the odometry need them.
3. **Get a batch file of each drive.** With AdvantageKit, make it from the log: in a replay, call `runner.startWritingBatches(path)`
   right after `runner.start(...)` (see [logging and replay](../using/logging-and-replay.md#batch-files)). Without it, the robot writes
   the file while it drives: with a USB stick in the RoboRIO, call `runner.startWritingBatches(Path.of("/U/home.batches"))` right after
   `runner.start(...)`, for the calibration drive only. It takes about 5 MB a minute at 250 odometry samples a second. Turn the robot
   off, and copy the file from the stick. Check what a file holds with `gtsamcalibrator inspect <file>`.
4. **Pass the cameras' pose solves as [pose candidates](../using/cameras.md#pose-candidates).** The cameras' calibration starts from
   one, of a frame that sees the trusted tag. With one tag on the wall there is no multi-tag solve, so pass the single-tag ones too, as
   that page shows; one with an ambiguity under 0.15 is needed.

The results go to `gtsamcalibrator-output` in the folder the calibrator is run from, which is its own folder when it is opened from
File Explorer (`--output` for another): a `.json` result and a `-report.txt`.

## At home: the cameras and the wheels

The usual calibration needs one AprilTag on a wall and an open floor in front of it.

**The trusted tag.** Mount one tag firmly, upright, and measure the height of its center above the floor. Its ID must be one of the
robot code's field layout. Where it hangs does not matter: its x, y and yaw define where the home "field" is, and its height may differ
from the layout's. Give its ID and height to the calibrator; give its roll and pitch too if it is not
upright and square to the floor.

**The log.** Record one log, of a few minutes:

1. Spin in place at a steady speed of at least 1 rad/s: at least three spins with a stop after each, some each way, and at least three
   full turns in all.
2. Drive slowly in front of the tag, near and far, from the side and straight on, so every camera sees it from many distances and angles.
3. While a camera sees the tag, turn in place both ways: turning is what tells a camera's time offset from a yaw of its mount.
4. Do it all twice through: the result is checked on each half of the log against the other.

Drive on flat floor. A moment in which the robot leans, such as on a bump, is
[left out by itself](gtsamcalibrator.md#a-robot-that-leans).

Other tags in view help: each is estimated as a free tag, so it adds information without needing a known pose.

**Run it:**

```
gtsamcalibrator robot home.batches --tag 8 --tag-height 0.55
```

It calibrates the wheel scale from the spins, then each camera's mount and time offset against the tag (with `--refine-intrinsics`, the
lens calibration too). The report gives, per camera, the values with their standard deviations, the coverage (frames, distances, view
angles, how far it turned each way in view of the tag), and whether the camera is **calibrated** (enough frames, and the data pinned its
mount down) and **confirmed** (each half of the log, calibrated alone, agrees with the other, and fits the tag at least as well with
the other half's values as with the old ones). It ends with Java lines to paste, for example:

```java
    // camera 0
    cameraConfig.robotToCamera = new Transform3d(new Translation3d(0.312480, 0.205113, 0.437902), new Rotation3d(0.001245, -0.349977, 0.785231));
    cameraConfig.timeOffsetSeconds = 0.007412;
```

A camera that is not calibrated keeps its old values, and the report says why: usually too few frames of the tag.

<figure>
<video controls autoplay loop muted playsinline src="../../media/calibrating-a-camera.mp4"></video>
<figcaption>A simulated home log, with one camera's configured mount 2.2 cm and 1.9° off. Every frame in which that camera saw the trusted
tag: the corners predicted with the configured mount miss by 25 px RMS; with the calibrated mount, by 0.5 px, the detection
noise.</figcaption>
</figure>

## The wheel scale

Spinning in place turns the wheels along known circles, so the yaw the wheels report against the gyro's gives the wheel scale, with no
camera or tag. `robot` includes it; on its own:

```
gtsamcalibrator odometry spins.batches
```

Spin as above, ideally on the carpet the robot drives on. The result is the odometry scale and the factor to multiply the wheel radius
by. It is confirmed after at least three spins and three full turns in all, when the turns both ways agree. Its limits: the gyro's own scale error is in the result, and so is any error in the
modules' locations, which turning in place cannot tell from the wheel radius.

## The swerve modules

Optional. `odometry` gives the scale all wheels share. `swerve` tells the modules apart: each module's wheel radius against the
others', and the error of its steering offset, from any log that drives and turns.

```
gtsamcalibrator swerve match.batches
```

- **When to run it:** when the step builder's kinematic residual stays high while the robot drives without slipping, after wheels or
  treads were changed on some modules only, or when a steering encoder may have moved. A robot whose modules agree gets "not
  confirmed: the logs show no module error to correct", and nothing needs changing. A log with much wheel slip gets the same line,
  since its values do not hold from one part of it to the next.
- **The log:** set `config.swerveModuleLocations` and build the steps with the step builder (see
  [the raw readings](../using/odometry.md#the-raw-readings)). Drive for a minute or more and turn both ways. A match log works; logs
  with much wheel slip give uncertain values. Driving without turning, or turning in place only, is refused, and so are module
  locations in another order than the modules or with y to the right, with the order that fits.
- **The result:** per module, the factor to multiply its wheel radius by, and the change of its steering offset in degrees and
  rotations, each with its standard deviation and whether it is confirmed. The values go into the drivetrain's own constants; the
  report spells out the offset's sign. The library has nowhere to put them.
- **Steering angles older than the distances** look like steering offsets while the robot turns more one way. The command measures such
  a lag, warns of it, and does not confirm offsets it moves. The fix is in how the robot code reads the signals: all of them at the
  same time, in one synchronized read.
- **With `odometry`:** the factors' mean is 1, so the two results do not overlap. Apply either first.
- **What to expect:** modules that agree lower the kinematic residual, which the [noise formula](../using/odometry.md#the-noise-formula)
  and the [slip rejection](../using/odometry.md#the-slip-rejection) read. A step's motion is fitted to all modules, which already
  averages their differences, so the odometry's drift barely changes.

Its limits are in the [reference](gtsamcalibrator.md#swerve).

## The odometry noise

Optional, and most teams can skip it: the library's defaults leave room for slip, and nothing else depends on this step. The values of the
[noise formula](../using/odometry.md#the-noise-formula) decide how much the localizer trusts the wheels. `--fit-noise` fits them from
logs: each accepted camera frame gives a fix (the robot's pose from that frame alone), and the odometry between fixes 0.5,
1 and 2 s apart shows how wrong it really was.

```
gtsamcalibrator robot home.batches --tag 8 --tag-height 0.55 --fit-noise
```

The logs need driving with tags in view, at different speeds, with the slips and bumps the robot meets in a match. The report gives each
value with its standard deviation, says which quality signals helped and which to drop, compares the predicted error with the actual
one, and checks the values on each half of the logs. It ends with `OdometryStepConfig` lines to paste. A value the logs cannot determine
keeps its old value, and the report says so: on logs without slips, for example, the two gains that widen the noise in a slip stay as
they are.

The translation's floor and its value per square root of a meter are never recommended below the library's defaults. The fit measures only
errors that are random from step to step; a slip pushes many steps the same way, and with smaller values the localizer would follow the
wheels too far where tags are weak. The report marks the values it raised, and shows the fitted ones too.

Fitted values that the check does not confirm are not used: the cameras are not calibrated again with them, and `--apply` skips them.

The fitted values hold at any odometry rate, so they stay right if the rate changes later.

## On a field: the tags

With the robot calibrated, a drive on a field learns its tag map:

```
gtsamcalibrator tags field.batches --apply robot.json
```

Drive past every tag from several distances and angles, slowly, twice through. If you give several logs, each must cover the whole
field, since their results are combined one tag at a time; logs of two halves do not line up with each other.

The map is pinned by the average of the layout's tags (`--gauge average`, the default), or by one tag whose pose you measured
(`--gauge reference --tag 7`; see [gauges](../using/learning.md#gauges)). The result is `tags.json`, and `layout.json`:
the learned tags as a WPILib field layout. [Use it](../using/learning.md#using-the-learned-field) in the robot code and in PhotonVision
in place of the official one. Tags that moved clearly from the layout are
flagged, to check with a tape measure. Tags the logs hardly saw stay at their layout poses, and the report lists them: drive past those
slowly, close and from both sides, and run it again.

`all` does everything at once on a field log with one measured tag: the wheels, the cameras against that tag, the tags, and then one
joint solve of the cameras and the tags together:

```
gtsamcalibrator all field.batches --tag 7 --tag-height 1.124
```

## What confirmed means

Every result is checked on data it was not fitted on: with several logs, each is held out in turn; with one log, its two halves are.
**Confirmed** means the estimates from the separate parts agree within their uncertainties, and the values fit the data they were not
fitted on about as well as the old values or better (at most 2% worse, which is noise). `swerve` differs in both. Its parts' values are reported, not compared with each
other: their difference counts through each value's spread over the log, which has to leave the value certain enough. And its
values, which may be nothing but noise, have to fit the data they were not fitted on better than the old values, in more windows
than chance gives.

**Not confirmed** comes with the reason, such as a camera that moved between logs or a half that saw too little. The Java lines are
printed all the same, under a comment that says they are not confirmed: do not paste those before a better log confirms them. A check of
this kind cannot see an error that every part shares, such as a wrong tag height given to the calibrator.

## Results into robot code

Paste the printed Java lines into the robot code's constants, or chain results into the next command with `--apply`: a later command
starts from the values the result files estimated, and the batch files themselves never change. See the
[gtsamcalibrator reference](gtsamcalibrator.md) for every command and option.
