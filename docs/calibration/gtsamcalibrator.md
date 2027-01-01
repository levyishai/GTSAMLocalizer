# gtsamcalibrator reference

```
gtsamcalibrator <command> [options] <batch files...>
gtsamcalibrator <command> --help
gtsamcalibrator gui [--port <port>] [--no-browser]
```

It reads [batch files](../using/logging-and-replay.md#batch-files), runs them through the same localizer the robot runs (`odometry` and
`swerve` read the odometry steps only), and prints a report. A calibration command also writes its result as JSON, which a person reviews
and `--apply` reads. Options and batch files come in any order; an option's value follows it or is joined with `=` (`--tag=8`). A batch
file may be a pattern, such as `logs/*.batches`.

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
(Browse… opens a file picker; a pattern such as `logs/*.batches` also works), set the options it needs, and Run. On Windows the picker
lists the other drives, such as a USB stick, in a drive's top folder (`C:\`). The page shows:

- the exact command line it runs, so the same run can be repeated from a terminal or a script;
- the report, as it is written;
- the values for the robot code, once the run ends: each camera's mount and time offset, the wheel scale and, with `--fit-noise`, the
  odometry noise, each with a Copy button, and **Copy all**. A value that is not confirmed says why, and the copied lines say so too, in
  a comment;
- **Save layout…**, after `tags` and `all`, which saves the learned field layout where you choose;
- the files the run wrote, each with View and Show in folder.

<figure>
<img src="../../media/calibrator-page.png" alt="gtsamcalibrator's page in a browser: the command buttons, the batch file and the options on the left; the command line, Run, four cameras' mounts and time offsets with copy buttons, and the report on the right">
<figcaption>The page after a <code>cameras</code> run on a simulated home log.</figcaption>
</figure>

| Option | What it does |
| --- | --- |
| `--port <port>` | The port to serve on (default: any free one). |
| `--no-browser` | Prints the page's address without opening it. |

One command runs at a time. To stop the calibrator, close its terminal window or press Ctrl+C in it; a command that is running stops
with it.

The page is served on this computer only (127.0.0.1), at the address the calibrator prints. That address carries a token made for the
run, and nothing is served without it, so another website open in the browser cannot start a command or read a file. Another user logged in
to the same computer may be able to see the address while the browser opens. The page views and reveals only the files its last command
wrote.

## Options of every calibration command

`swerve` takes `--output` only.

| Option | What it does |
| --- | --- |
| `--output <folder>` | Where the result and the report go. The default is `gtsamcalibrator-output` in the current folder; files of the same command there are replaced. After a command that failed, a warning says when an earlier run's files are still there. |
| `--apply <result.json>` | Applies an earlier command's result to the batches before solving, such as the `odometry` result to `cameras`, or a `robot` result to `tags`. May be given more than once; later files win. Only what the result estimated is applied. A camera it did not calibrate, and an odometry scale or an odometry noise it did not confirm, are skipped, with a note. |
| `--priors <file>` | Changes priors and solver settings, by the Java config's field names, such as `{"cameras": {"all": {"mountPriorStandardDeviations": {"x": 0.03}}}}`. Every standard deviation must be above zero. The gauge, the reference tag, its hold and the smoother's window are set by the command's flags, so a file that sets them is refused. A calibration holds the robot to the flat floor as strictly as the defaults do, with the [gyro's tilt](#a-robot-that-leans) and the cameras' [tag shift](../using/cameras.md#pixel-noise) and timing noise off, whatever the batch file's config says; this file can change that too. |
| `--lag <seconds>` | The smoother's window during the solves, at least 3 s. The default holds each whole log, so the batch solve at the end of each run uses all of it; a shorter window uses less memory on very long logs. |
| `--maximum-tag-distance <m>` | Leaves out tags estimated, from their size in the image, to be farther than this from their camera. A batch file holds only what the robot code passed on, so this can only tighten a cutoff the robot code already has. |
| `--allow-tilting` | Uses the frames taken while the robot leans, which are [left out otherwise](#a-robot-that-leans). |

Every value comes with its standard deviation and whether the data tightened it, and every result is checked on data it was not fitted on
(see [what confirmed means](calibrating-a-robot.md#what-confirmed-means)). The reports print the priors the estimates used.

### A robot that leans

A robot that crosses a bump or is pushed leans, and a camera on a leaning robot looks the same as a camera mounted at an angle. So a
calibration takes the robot as standing level, and leaves out the frames that do not fit that: those taken while the robot leans by more
than 3°, and for half a second before and after. It finds them by the gyro's pitch and roll in the log, measured from their usual value in
that log, and prints how many it left out. You need to do nothing, and a log with a few bumps calibrates as well as one without.

`--allow-tilting` uses those frames too, and tilts the cameras with the robot by the gyro, if the log's config has `gyroTilt` on (it is on by
default). The cameras' angles then depend on the gyro: one that reads half a degree off on flat floor turns every camera by about as much,
and the result can still be confirmed, since every part of the log agrees on it. Use it only when the robot leans in most of the log, and the
gyro reads zero on flat floor.

- A log whose config has `gyroTilt` off gives a warning with `--allow-tilting`, since its leaning frames are then taken as level.
- A log whose steps carry no pitch and roll gives a note: nothing can be left out of it. Calibrate it from a drive on flat floor.
- `benchmark` runs a log as the robot did, leaning frames included.

## odometry

The wheel scale: how much farther the robot really moves than its wheels report. Each stretch of turning in place (at least a quarter
turn, moving less than 0.1 m/s) gives its own scale, from the gyro's yaw against the wheels'; steps that drive, collide or set the gyro
are left out. It is confirmed with three or more stretches and three or more turns in all, some each way, when the turns both ways agree. `robot` and `all` use it for
the cameras only when it is confirmed.

| Option | What it does |
| --- | --- |
| `--fit-noise` | Also fits the [odometry noise formula](calibrating-a-robot.md#the-odometry-noise). Optional; most teams can skip it. The translation's floor and value per square root of a meter are not recommended below the library's defaults. The logs need driving with tags in view, calibrated cameras (`--apply` a `cameras` or `robot` result) and tags where the config says they are. At home, use `robot --fit-noise` instead. |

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
- Steering angles that are older or newer than the distances they come with, such as signals of two devices that are not read
  synchronized, look like steering offsets while the modules steer more one way than the other. So the lag between them is fitted
  too, in milliseconds with its standard deviation, from how the misfit follows the steering rate. No offset is confirmed when a clear
  lag (three standard deviations and 2 ms) moves one of them by more than 0.25°, or when the driving does not tell the two apart. The
  factors, which a lag barely reaches, still can be. A clear lag is also a warning of its own, since it makes the odometry worse.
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
lower, and how many it takes, and `steeringLagSeconds`, how much older the steering angles are than the distances. `--apply` does not
take `swerve.json`.

Limits:

- The factors' mean is 1: driving cannot tell the scale all wheels share. [`odometry`](#odometry) finds that scale, so applying both
  results corrects nothing twice.
- The gyro's scale and drift are not estimated. The gyro only gives the direction of each stretch's turn, so its scale does not
  reach the values, and nothing in a batch file can tell it from the wheels' common scale.
- The module locations are taken as exact.
- A wheel that spins more than the others through the whole log reports more than it drove, and reads as a smaller wheel (a factor
  below 1); one that drags reads as a larger one. Slip now and then is weighted down; slip all the way through is not.
- Modules whose distances and angles both arrive later than the gyro's read as a steering offset while the robot turns one way. Turning
  both ways cancels it.
- The part of the steering offsets that all modules share shows only while the robot turns, and is the least certain.

## cameras

Each camera's mount and time offset, against one trusted tag whose height, roll and pitch are known; its x, y and yaw define the solve's
field. In stages: the mounts, then the time offsets with the mounts fixed, then a short joint solve. Each stage is kept, per camera,
only if the trusted tag's residuals did not get worse and the data tightened the values. Other tags in view are estimated as free tags;
one that no calibrated camera sees is left out of the result. The solve starts from a [pose candidate](../using/cameras.md#pose-candidates)
of a frame that sees the trusted tag, so the logs must hold one: a multi-tag solve, or a single tag's with an ambiguity under 0.15. The
robot code may have solved it with the tag at another height than `--tag-height`.

| Option | What it does |
| --- | --- |
| `--tag <id>` | The trusted tag (default: the config's reference tag). |
| `--tag-height <m>` | The height of its center above the floor (default: the batch file's layout). |
| `--tag-roll <deg>`, `--tag-pitch <deg>` | Its roll and pitch, as in a WPILib layout (default: the layout's, 0 for an upright tag). |
| `--refine-intrinsics` | Also estimates the lens calibration, in the joint solve, around PhotonVision's. |
| `--keep-time-offsets` | Keeps the time offsets as they are; a camera that looks more than 5 ms late or early is still reported. |
| `--ignore-other-tags` | Uses the trusted tag only. |

Result: `cameras.json`, per camera its mount (x, y, z in meters; roll, pitch, yaw in radians), time offset and intrinsics, each with the
start value, the estimate and its standard deviations, the stages and whether each was kept, the coverage, and the check. A mount's
standard deviations are along the camera's own axes, in the order roll, pitch, yaw, x, y, z.

## robot

`odometry`, then `cameras` with the odometry result, on the same batch files. Takes the `cameras` options, and:

| Option | What it does |
| --- | --- |
| `--fit-noise` | After the cameras, fits the odometry noise formula against them, then calibrates the cameras again with the fitted noise, while that changes them by more than half a standard deviation (at most three passes). A noise that is not confirmed is reported, and not used. |

Result: `robot.json`, with both results; `--apply` takes it as one file.

## tags

A field's tag map, for a robot whose cameras are calibrated. Every tag's whole pose is estimated, from the batch file's layout.

| Option | What it does |
| --- | --- |
| `--gauge <average\|reference>` | What pins the map: the layout's average (the default), or one reference tag. |
| `--tag <id>` | The reference tag (default: the config's). |
| `--hold <planar\|full>` | What the reference tag holds: its x, y and yaw (the default here, unlike the live config's `FULL_POSE`), or its whole pose. |
| `--map` | Also writes `map.txt`, the library's own map, for a localizer that [goes on learning](../using/learning.md#going-on-learning-from-an-earlier-run) from it. |

A tag the logs hardly saw keeps its layout pose in every result file: one whose angle is known to worse than 1.5° (one standard deviation),
or whose position to worse than 2 cm beyond what all tags share through the gauge. The report says where the logs put it. A tag that is
clearly away from its layout pose keeps its estimate.

Results: `tags.json` (every tag's start, estimate, standard deviations and deviation from the layout, with large ones flagged) and
`layout.json` (the learned tags as a WPILib AprilTag field layout, to [use](../using/learning.md#using-the-learned-field) in the robot
code and in PhotonVision).

With several logs, each must cover the whole field: their results are combined one tag at a time, so what a log measured between its
tags is lost, and logs of two halves of the field do not line up with each other. From one log, `map.txt` holds the
solve's joint covariance, so a localizer that goes on learning from it knows the distances between tags better than each tag's place.
With several, it holds each tag's own covariance only.

## all

The staged run on field logs with one tag whose height, roll and pitch are trusted: the odometry (when the logs turn in place), the
cameras against that tag, the tags with those cameras, then one joint solve of the cameras and the tags. The joint solve holds the
trusted tag's whole pose; on the average gauge, the map is then moved to where that gauge pins it. Takes the `cameras` options (but
not `--ignore-other-tags`) and the `tags` options, and:

| Option | What it does |
| --- | --- |
| `--from-scratch` | Frees everything at once instead, from the batch file's values. Quantities that trade off (a camera's pitch against a tag's height) are warned about; prefer the staged run. |

Results: `all.json` and `layout.json`, and with `--map` also `map.txt`.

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

It exits with an error when a localizer faults, since its times are then not those of a working localizer.

## inspect

Lists what each batch file holds: its localizers (one per localizer the robot code created), cameras and layout, estimation switches,
time span, odometry rate, frames per camera with their tags and pose candidates, resets, the turning in place the odometry calibration
can use, and which inputs a calibration needs are missing. `--maximum-tag-distance` counts the tags as a calibration with that
option would see them.

## Exit codes

| Code | Meaning |
| --- | --- |
| 0 | Done. The result may still be not confirmed: the report and the result file's `confirmed` say so. |
| 1 | The command failed; the message says why (a file that cannot be read, no usable data, a value that cannot be used). |
| 2 | The command line is wrong. |
| 3 | The command stopped on an unexpected problem; please [report it](https://github.com/levyishai/GTSAMLocalizer/issues) with the message. |
