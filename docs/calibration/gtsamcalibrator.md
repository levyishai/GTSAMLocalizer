# gtsamcalibrator reference

```
gtsamcalibrator <command> [options] <batch files...>
gtsamcalibrator <command> --help
gtsamcalibrator gui [--port <port>] [--no-browser]
```

It reads [batch files](../using/logging-and-replay.md#batch-files), runs them through the same localizer the robot runs (`odometry`
and `swerve` read the odometry steps only), and prints a report. A calibration command also writes its result as JSON, which a person reviews and `--apply` reads. Options and batch files come
in any order; an option's value follows it or is joined with `=` (`--tag=8`). A batch file may be a pattern, such as `logs/*.batches`.

| Command | What it does |
| --- | --- |
| [`odometry`](#odometry) | The wheel scale, from turning in place, with the gyro as the reference. No camera needed. |
| [`swerve`](#swerve) | Each swerve module's wheel radius against the others', and its steering offset, from driving. Optional. |
| [`cameras`](#cameras) | The cameras' mounts and time offsets (and lens calibrations), against one trusted tag. |
| [`robot`](#robot) | `odometry`, then `cameras` with its result: the usual calibration at home. |
| [`tags`](#tags) | A field's tag map, for a calibrated robot. |
| [`all`](#all) | `odometry`, `cameras` and `tags`, then one joint solve of the cameras and the tags. |
| [`benchmark`](#benchmark) | The solver's time per loop and its memory, on a log. |
| [`inspect`](#inspect) | What a batch file holds. |
| [`gui`](#in-the-browser) | Every command above as a form, on a page in the browser. |

Without arguments it prints its help. Opened from Windows' File Explorer, which gives it none, it runs `gui` instead.

## In the browser

`gtsamcalibrator gui` serves a page and opens it in the browser: the same commands as a form. Pick a command, add the batch files
(Browse… opens a file picker; a pattern such as `logs/*.batches` also works), set the options it needs, and Run. The page shows:

- the exact command line it runs, so the same run can be repeated from a terminal or a script;
- the report, as it is written;
- the files the run wrote, each with View and Show in folder.

<figure>
<img src="../../media/calibrator-page.png" alt="gtsamcalibrator's page in a browser: the command buttons, the batch file and the options on the left; the command line, Run and the report of a finished cameras run on the right">
<figcaption>The page after a <code>cameras</code> run on a simulated home log.</figcaption>
</figure>

| Option | What it does |
| --- | --- |
| `--port <port>` | The port to serve on (default: any free one). |
| `--no-browser` | Prints the page's address without opening it. |

One command runs at a time. To stop the calibrator, close its terminal window or press Ctrl+C in it; a command that is running stops
with it.

The page is served on this computer only (127.0.0.1), at the address the calibrator prints. That address carries a token made for the
run, and nothing is served without it, so neither another website open in the browser nor another user of the computer can start a
command or read a file. The page views and reveals only the files its last command wrote.

## Options of every calibration command

`swerve` takes `--output` only.

| Option | What it does |
| --- | --- |
| `--output <folder>` | Where the result and the report go. The default is `gtsamcalibrator-output` in the current folder; files of the same command there are replaced. |
| `--apply <result.json>` | Applies an earlier command's result to the batches before solving, such as the `odometry` result to `cameras`, or a `robot` result to `tags`. May be given more than once; later files win. A camera the result did not calibrate is skipped, with a note. |
| `--priors <file>` | Changes priors and solver settings, by the Java config's field names, such as `{"cameras": {"all": {"mountPriorStandardDeviations": {"x": 0.03}}}}`. Every standard deviation must be above zero. The gauge, the reference tag, its hold and the smoother's window are set by the command's flags, so a file that sets them is refused. |
| `--lag <seconds>` | The smoother's window during the solves, at least 3 s. The default holds each whole log, so the batch solve at the end of each run uses all of it; a shorter window uses less memory on very long logs. |
| `--maximum-tag-distance <m>` | Leaves out tags estimated, from their size in the image, to be farther than this from their camera. A batch file holds only what the robot code passed on, so this can only tighten a cutoff the robot code already has. |
| `--rebuild-odometry` | Builds every odometry step again before solving, from the [raw readings](../using/odometry.md#the-raw-readings) the steps of a swerve drive carry. See [building the odometry steps again](#building-the-odometry-steps-again). |

Every value comes with its standard deviation and whether the data tightened it, and every result is checked on data it was not fitted on
(see [what confirmed means](calibrating-a-robot.md#what-confirmed-means)). The reports print the priors the estimates used.

## Building the odometry steps again

`--rebuild-odometry` builds every odometry step of the batch files again before anything is solved, with a step builder that
follows the one robot code runs calculation by calculation. A log can so be solved with a
[step builder option](../using/odometry.md#the-midpoint-steering-angle) the robot did not run with, to see what the option would
have done on that match.

It needs what `GTSAMOdometryStepBuilder` records unless `shouldRecordModuleReadings` is off: the gyro's yaw change and each
module's readings on every step, and the swerve module locations in the config (`config.swerveModuleLocations`). A file without module locations, or without a single step that
carries readings, is refused. A step without readings, such as one robot code built another way, is kept as logged, and the report
counts both kinds.

The step builder's settings are `OdometryStepConfig`'s defaults, changed by `odometrySteps` in the `--priors` file, by the Java
class's field names:

```json
{"odometrySteps": {"isMidpointSteeringAngleEnabled": true, "moduleSlipRejectionSpeedMetersPerSecond": 0.5}}
```

`odometrySteps` without `--rebuild-odometry` is refused, since nothing would use it. With `benchmark`, each `--priors` file is a
setting, so two files compare two options on the same logs.

What a rebuilt step keeps, and what it gets:

- **Kept:** its times, its raw readings, and its gyro jump and collision flags. What decided the flags (the calls of
  `expectGyroJump`, and the gyro's tilt and acceleration) is not in a batch file, so the thresholds in `odometrySteps` change nothing.
- **Built again:** its motion, its kinematic residual, its wheel yaw change and its standard deviations.
- **The standard deviations** are the noise formula's with the settings given. A batch file does not hold the robot code's own noise
  values, so give them under `odometrySteps`, or apply a result that has them (`--apply` with an `odometryNoise`), when they are not
  the defaults.

With the settings the robot ran with, the rebuilt steps are the logged ones up to rounding: the computer's sine and cosine may differ
from the robot's in the last bit.

## odometry

The wheel scale: how much farther the robot really moves than its wheels report. Each stretch of turning in place (at least a quarter
turn, moving less than 0.1 m/s) gives its own scale, from the gyro's yaw against the wheels'; steps that drive, collide or set the gyro
are left out. It needs three or more turns in all, both ways; it is confirmed when the turns both ways agree.

| Option | What it does |
| --- | --- |
| `--fit-noise` | Also fits the odometry noise formula. The logs need driving with tags in view, calibrated cameras (`--apply` a `cameras` or `robot` result) and tags where the config says they are. At home, use `robot --fit-noise` instead. |

Result: `odometry.json`, with the odometry scale, its standard deviation, the turns behind it, and the wheel radius factor.

## swerve

Each swerve module against the others: the factor its wheel radius is off by, relative to the modules' mean, and the error of its
steering offset. A rigid robot's modules move together, so over a stretch of driving each module's displacement must equal the robot's
translation plus its turn about the module's location. What is left over is the kinematic residual, and the values are those that
leave the least of it. No camera is needed. The command is optional: no other command needs its result, and the library applies none
of it.

The logs:

- Any driving that also turns, such as a match, or a minute of driving around while turning both ways.
- The batch files must carry the [module locations and the module readings](../using/odometry.md#the-raw-readings) of every step.
  A file without them is refused, with what to set.
- Steps with a collision, a gyro jump or a steering angle set anew, and stretches standing still, are left out, and a gap in time
  ends the stretch before it; the report counts them.

How it works:

- The steps are summed into windows of 0.2 m of driving. The values are fitted with every module's displacement taken as measured,
  so the encoders' noise does not pull the factors down, and windows that fit badly (a wheel slipping) get less weight.
- A value's standard deviation is the larger of two: what the residuals' variance gives, and the spread of the value when each eighth
  of the logs is left out in turn, which also sees errors that last longer than a window. When the logs without one of their
  eighths do not determine the values, the spread is unknown and no value is confirmed.
- A value is confirmed when it is certain enough (0.005 for a factor, 0.5° for an offset) and the values of each of the logs' two
  parts (alternating eighths), solved alone, lower the kinematic residual in more of the other part's windows than chance gives.
  Values that are noise lower it in about half of the windows; the count has to be above half by three standard deviations of a
  count of coin flips (94 of 150 windows). The report gives both counts.
- A drivetrain with nothing to correct is reported as "not confirmed: the logs show no module error to correct": its values are
  noise. So is a log whose module errors do not hold from one eighth to the next.

Refused, with the reason:

- Logs that do not determine the values. Driving without turning leaves the steering offset all modules share open, and turning in
  place leaves the modules' differences open. With sensor noise both would still give values, so the command compares what each
  direction of the values leaves with what the solution leaves, which is noise, and refuses under twice that.
- Module locations that fit the driving only in another order, or with y negated. Such locations do not show in the values, so the
  other layouts are solved too: every order for up to four modules, every swap of two locations for more, each mirrored as well.
  The locations are refused when another layout leaves less than half their residual over all windows, with values a drivetrain
  can have, and that layout is named. Driving cannot tell a layout from the same layout turned by half a turn, so the named order
  may be that one.
- Values no working drivetrain has: a factor more than 25% from 1, or an offset beyond 0.5 rad.
- Module locations that are not numbers or all at one place, fewer than three modules, and too little driving.

Result: `swerve.json` and the report. Per module, in the order of the module locations:

| Value | What to do with it |
| --- | --- |
| `wheelRadiusFactor` | Multiply the module's wheel radius in the drivetrain's constants by it. |
| `steeringOffsetChangeRadians`, with `degrees` and `rotations` | Add it to the steering angle the robot code reads, counter-clockwise positive. An offset that is added to the encoder's raw angle, as a CANcoder's `MagnetOffset` is (in rotations), becomes the old offset plus the change. An offset the code subtracts from the raw angle becomes the old offset minus the change. |

Each value has its standard deviation, the two parts' values, and whether it is confirmed. The result also has the kinematic
residual without and with the values, and for each part (`heldOutParts`) its windows, how many of them the other part's values
lower, and how many it takes. `--apply` does not take `swerve.json`.

Limits:

- The factors' mean is 1: driving cannot tell the scale all wheels share. [`odometry`](#odometry) finds that scale, so applying both
  results corrects nothing twice.
- The gyro's scale and drift are not estimated. The gyro only gives the direction of each stretch's turn, so its scale does not
  reach the values, and nothing in a batch file can tell it from the wheels' common scale.
- The module locations are taken as exact.
- A wheel that spins more than the others through the whole log reports more than it drove, and reads as a smaller wheel (a factor
  below 1); one that drags reads as a larger one. Slip now and then is weighted down; slip all the way through is not.
- A module whose readings arrive later than the gyro's reads as a steering offset while the robot turns one way. Turning both ways
  cancels it.
- The part of the steering offsets that all modules share shows only while the robot turns, and is the least certain.

## cameras

Each camera's mount and time offset, against one trusted tag whose height, roll and pitch are known; its x, y and yaw define the solve's
field. In stages: the mounts, then the time offsets with the mounts fixed, then a short joint solve. Each stage is kept, per camera,
only if the trusted tag's residuals did not get worse and the data tightened the values. Other tags in view are estimated as free tags.

| Option | What it does |
| --- | --- |
| `--tag <id>` | The trusted tag (default: the config's reference tag). |
| `--tag-height <m>` | The height of its center above the floor (default: the batch file's layout). |
| `--tag-roll <deg>`, `--tag-pitch <deg>` | Its roll and pitch, as in a WPILib layout (default: the layout's, 0 for an upright tag). |
| `--refine-intrinsics` | Also estimates the lens calibration, in the joint solve, around PhotonVision's. |
| `--keep-time-offsets` | Keeps the time offsets as they are; a camera that looks more than 5 ms late or early is still reported. |
| `--ignore-other-tags` | Uses the trusted tag only. |

Result: `cameras.json`, per camera its mount (x, y, z in meters; roll, pitch, yaw in radians), time offset and intrinsics, each with the
start value, the estimate and its standard deviations, the stages and whether each was kept, the coverage, and the check.

## robot

`odometry`, then `cameras` with the odometry result, on the same batch files. Takes the `cameras` options, and:

| Option | What it does |
| --- | --- |
| `--fit-noise` | After the cameras, fits the odometry noise formula against them, then calibrates the cameras again with the fitted noise, while that changes them by more than half a standard deviation (at most three passes). |

Result: `robot.json`, with both results; `--apply` takes it as one file.

## tags

A field's tag map, for a robot whose cameras are calibrated. Every tag's whole pose is estimated, from the batch file's layout.

| Option | What it does |
| --- | --- |
| `--gauge <average\|reference>` | What pins the map: the layout's average (the default), or one reference tag. |
| `--tag <id>` | The reference tag (default: the config's). |
| `--hold <planar\|full>` | What the reference tag holds: its x, y and yaw (the default here, unlike the live config's `FULL_POSE`), or its whole pose. |

Results: `tags.json` (every tag's start, estimate, standard deviations and deviation from the layout, with large ones flagged), `map.txt`
(a map the localizer loads) and `layout.json` (a WPILib AprilTag field layout).

## all

The staged run on field logs with one tag whose height, roll and pitch are trusted: the odometry (when the logs turn in place), the
cameras against that tag, the tags with those cameras, then one joint solve of the cameras and the tags. The joint solve holds the
trusted tag's whole pose; on the average gauge, the map is then moved to where that gauge pins it. Takes the `cameras` options (but
not `--ignore-other-tags`) and the `tags` options, and:

| Option | What it does |
| --- | --- |
| `--from-scratch` | Frees everything at once instead, from the batch file's values. Quantities that trade off (a camera's pitch against a tag's height) are warned about; prefer the staged run. |

Results: `all.json`, `map.txt` and `layout.json`.

## benchmark

Runs the batch files through the localizer at full speed, with the config they hold, and reports the time per loop (mean, 99th
percentile and maximum), the loops over twice the median by what happened in them (a recovery, a covariance, an estimation report,
many frames), the slowest loops, and the peak memory. Times are the computer's; a robot controller is slower.

| Option | What it does |
| --- | --- |
| `--priors <file>` | A setting to compare: the config changed by the file, which here may also set `smootherLagSeconds` and the gauge. May be given more than once; each is run after the batch files' own config, and the report ends with a table of them. |
| `--output <folder>` | Also writes the report there. |
| `--lag <seconds>` | The smoother's window (default: the batch files' own). The calibrations' 3 s minimum does not apply. |
| `--apply`, `--maximum-tag-distance` | As for the calibration commands. |
| `--rebuild-odometry` | As for the calibration commands, for each setting with the `odometrySteps` of its `--priors` file, and with the defaults for the batch files' own config. |

It exits with an error when a localizer faults, since its times are then not those of a working localizer.

## inspect

Lists what each batch file holds: its localizers (one per localizer the robot code created), cameras and layout, estimation switches,
time span, odometry rate, frames per camera and the tags in them, resets and pose candidates, the turning in place the odometry
calibration can use, and which inputs a calibration needs are missing. `--maximum-tag-distance` counts the tags as a calibration with that
option would see them.

## Exit codes

| Code | Meaning |
| --- | --- |
| 0 | Done. |
| 1 | The command failed; the message says why (a file that cannot be read, no usable data, a value that cannot be used). |
| 2 | The command line is wrong. |
| 3 | The command stopped on an unexpected problem; please report it with the message. |
