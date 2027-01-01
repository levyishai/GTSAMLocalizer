# Simulation results

Everything on this page is measured in simulation, where the truth is known exactly. Each number names the test or the run it comes from:
the tests run in CI on every change, with limits set from requirements, and print the numbers below (`ctest --preset msvc-release
--output-on-failure -V` shows them). What simulation cannot show is listed [at the end](#what-simulation-does-not-model); the [real-robot
validation](real-robot.md) is for that.

## How it is measured

- **Position error:** the distance between the estimated and the true position, on the floor. **RMS** is over every loop from a settle
  time on (each result names it), and **max** is the largest over the same loops.
- **Heading error:** the largest difference between the estimated and the true heading, over the same loops.
- The numbers from the C++ tests are what they print with release 2026.0.0. The rows that name an animation's run, and the
  sections that name `tools/docs/DocsRuns.cpp`, come from that program instead. Anyone can run both again from this repository.
- The PhotonVision runs come from a robot project outside this repository, so they cannot be run again from it. The series their
  animations draw are kept in `docs/media/runs/`, and each section says which of its numbers those series reproduce. They were driven with
  a pre-release of the library; the same inputs [solved again with the current one](#solved-again-with-the-current-library) give the same
  or a smaller error.

## The two simulators

**The C++ simulator** (`simulator/`) drives a synthetic robot on the 2026 field and injects errors on purpose: tags off the layout, wrong
camera mounts and lenses, camera time offsets, a wheel radius error, wheel slips and collisions, mirrored detections, outlier corners,
wrong resets. Its camera model is written separately from the localizer's and checked against OpenCV, so a convention mistake cannot
hide in both. Unless a test says otherwise:

| Part | Setting |
| --- | --- |
| Robot path | A sweeping figure across the field at up to about 3 m/s, turning and spinning all the while. |
| Cameras | Four, one near each corner of the robot, facing outward and tilted 20° up; 1280×800, 30 frames a second, 35 ms latency with 10 ms of jitter, 0.5 px corner noise, tags up to 6 m. The localizer is told 1 px. The tags are exactly where the layout says and the robot stands level unless a test says otherwise, so the settings for that on a real field (the tag shift, the timing noise and the gyro's tilt) are off. |
| Odometry | 250 Hz; every step has its own random error of 0.2 mm and 2% of its length. Random errors mostly cancel, so over 10 m or more this is a drift of only 0.1 to 0.3% of the distance, much less than a real swerve's. The tests about drift add a wheel radius error, a slip or a collision. Reported to the localizer as 1.5 times the real noise. |
| Pose candidates | One per frame, with 3 cm and 0.6° of noise. |

**PhotonVision's simulation** runs a WPILib robot project with GTSAMLocalizer beside WPILib's `SwerveDrivePoseEstimator`, which gets
each camera's PhotonVision pose solve in the usual way: standard deviations that grow with the distance to the tags and shrink with
their number, and solves with an ambiguity over 0.4, tags beyond 7 m, or an implausible jump from the current estimate rejected. Its
runs on this page were made with the same settings off, and 1 px.

## Against WPILib's estimator

In PhotonVision's simulation, for 90 s, on a field whose every tag is moved from the official layout by 5.8 cm and 1.4° on average (6.5 cm
RMS, up to 14 cm and 3.2°), with wheels that read 2% long and slip. Both estimators are given the official layout. GTSAMLocalizer learns
the field as it drives (`createLearnFull()`); WPILib's estimator cannot, so the layout's error stays in every pose solve it gets. The two
runs share the field, except that in the first the measured tag sits exactly at its layout's x, y and yaw. Each frame is stamped with
the time of the pose it was rendered from (see [PhotonVision's simulated timestamps](#photonvisions-simulated-timestamps)). The kept
series (`photonvision-reference-tag.npz`, `photonvision-average-gauge.npz`) reproduce every number of the table: `render_comparison.py`
and `render_learning.py` print them.

| Gauge | GTSAMLocalizer, RMS (max) | WPILib's estimator, RMS (max) | Learned map, RMS |
| --- | --- | --- | --- |
| One tag measured (`REFERENCE_TAG`) | **0.94 cm** (4.7 cm) | 16.7 cm (43.0 cm) | 1.4 cm, from 6.7 cm (10 tags) |
| No tag measured (`AVERAGE`) | **4.6 cm** (7.1 cm) | 17.6 cm (44.5 cm) | 3.9 cm, from 6.9 cm (10 tags) |

RMS and max are after the first 5 s. With no tag measured, the learned map's place as a whole follows the official layout's average, which
on this field is itself about 2 cm off the real one: most of the difference between the two runs is that (see
[gauges](../using/learning.md#gauges)).

<figure>
<video controls autoplay loop muted playsinline src="../../media/comparison-reference-tag.mp4"></video>
<figcaption>One tag measured, at three times real speed. Each tag is a square where it really is, a cross where the official layout
puts it, and a dot where the learned map puts it, at their true scale.</figcaption>
</figure>

<figure>
<video controls autoplay loop muted playsinline src="../../media/comparison-average-gauge.mp4"></video>
<figcaption>No tag measured.</figcaption>
</figure>

<figure>
<video controls autoplay loop muted playsinline src="../../media/advantagescope-comparison.mp4"></video>
<figcaption>One tag measured, replayed in AdvantageScope, with the learned tag poses drawn as axes.</figcaption>
</figure>

## Far from the tags

The same PhotonVision simulation, on a field built exactly to its layout, with every camera's mount and lens right: nothing to learn,
so the tags are fixed. PhotonVision renders only two tags, the blue alliance wall's corner tags 29 and 30 (43 cm apart, 0.55 m up),
and the robot drives 5.8 to 7.3 m from them, facing them, with two cameras at its front corners that see the two tags for most of the
run. Both estimators keep the whole official layout. The scenario is built to be hard for both: weak pose solves and wheels that
cannot be trusted.

| Part | Setting |
| --- | --- |
| Cameras | Two, 0.3 m forward, 0.15 m to each side and 0.5 m up, tilted 11.5° up and turned 12° outward; 1600×1200 with a 96.6° diagonal field of view. Each frame is stamped with the time of the pose it was rendered from (see [PhotonVision's simulated timestamps](#photonvisions-simulated-timestamps)). |
| Driving | 90 s: toward the tags and back, and across, at about 0.6 m/s each way, the heading swinging up to about 35° from square to the wall, each motion reversing at full speed every 2 to 4 s. |
| Corner noise | 0.6 px on average (0.25 px in the other PhotonVision runs), with a standard deviation of 0.2 px: closer to what small, far tags show. |
| Wheels | No radius error. A wheel slips whenever it accelerates or brakes harder than 2 m/s², each time by its own random amount, up to 40% extra travel and 20% on average, and every wheel step has 3% noise. |
| Start | Both estimators are reset to the true pose before the robot moves. No pose solve here is within the 5 m the localizer requires to start on its own. |
| GTSAMLocalizer | The library's defaults. |
| WPILib's estimator | A solve of n tags at an average distance d gets standard deviations of 0.02 d²/n² m and 0.05 d²/n² rad. Solves beyond 7 m, with an ambiguity over 0.4, or far from the current estimate are dropped. |

| Run | GTSAMLocalizer, RMS (max) | WPILib's estimator, RMS (max) | The wheels alone, RMS (max; at the end) |
| --- | --- | --- | --- |
| First | **2.1 cm** (6.4 cm) | 18.2 cm (44.1 cm) | 11.9 cm (20.6 cm; 10.0 cm) |
| Repeated | **1.9 cm** (5.3 cm) | 17.8 cm (40.0 cm) | 10.2 cm (25.0 cm; 18.2 cm) |

RMS and max are after the first 5 s. Each logged pose is compared with the true pose at the time it was logged, interpolated between
the true poses the robot project simulated at each odometry sample. The simulation runs in real time, so the two runs, with the same
settings, are not identical. WPILib's estimator was not tuned for this scenario; a differently tuned estimator could do better or
worse here, and these runs do not measure that.

Both estimators get the same frames, each through its own filter: tags beyond 7 m are left out of both, and the robot reaches 7.3 m
from these tags. Two tags 43 cm apart, 6 m away, make a weak pose solve: WPILib's estimator, fed the solves, was worse than the wheels
alone in both runs. GTSAMLocalizer fits the tags' corners against the last two seconds of motion, and its gate rejected none of the
frames in either run. By the robot project's own report, it did not use 175 frames in each run, under 4%: 173 from before it had its
first pose (`REJECTED_NOT_INITIALIZED`) and 2 too old to use (`REJECTED_TOO_OLD`).

Most of GTSAMLocalizer's error is sideways to the tags: these two tags show a robot 4 cm to the side almost as they show one turned
0.4°, so how far the localizer trusts the gyro decides much of it. Its heading error was 0.25° RMS in both runs, against 0.62° and 0.66°
for WPILib's estimator. Its error changed by at most 5.0 cm within one 20 ms loop (3.4 cm at the 99th percentile), against 6.4 and
6.5 cm (4.3 and 4.4 cm) for WPILib's estimator. A logged pose and the logged truth are a few milliseconds apart, which alone shows as
up to 3 cm of change per loop, even for the wheels' pose. Compared with the truth at its own time (from the re-solved batch file),
GTSAMLocalizer's error changed by at most 2.0 and 2.1 cm in one loop.

The kept series (`photonvision-far-two-tags.npz` and `-repeat.npz`) reproduce every number of the table; `render_comparison.py`
prints them. The re-solved numbers, here and below, need each run's batch file, which is not in the repository.

<figure>
<video controls autoplay loop muted playsinline src="../../media/comparison-far-tags.mp4"></video>
<figcaption>The first run, at 1.5 times real speed.</figcaption>
</figure>

<figure>
<video controls autoplay loop muted playsinline src="../../media/advantagescope-far-tags.mp4"></video>
<figcaption>The same run in AdvantageScope, at 1.5 times real speed, with only the two tags drawn: GTSAMLocalizer's pose in green,
WPILib's estimator's in red. Each line runs from the robot to the tag in that camera's pose solve for WPILib's estimator, when it has
one; the table is each pose's error now and its RMS so far.</figcaption>
</figure>

### When timestamps scatter

A camera's timestamps can also scatter from frame to frame; no simulation here measures by how much a real camera's do. A third run
stamped each frame off at random, with a standard deviation of 8 ms. Live, with the library's defaults, GTSAMLocalizer's error was
6.3 cm RMS and WPILib's estimator's 18.6 cm (`photonvision-far-two-tags-jitter.npz` reproduces both). The run's batch file was then
re-solved with the current library and each value of [`captureTimeStandardDeviationSeconds`](../using/cameras.md#time):

| `captureTimeStandardDeviationSeconds` | RMS (max) | Largest change of the error within one loop (99th percentile) | Loops whose error changed by over 5 cm |
| --- | --- | --- | --- |
| 0, the default | 6.2 cm (23.2 cm) | 21.4 cm (5.4 cm) | 53 |
| 0.004 | 2.6 cm (10.4 cm) | 7.0 cm (3.5 cm) | 15 |
| 0.008, the scatter | **2.4 cm** (8.5 cm) | 6.2 cm (2.3 cm) | 1 |
| 0.012 | 2.5 cm (7.4 cm) | 4.8 cm (1.9 cm) | 0 |

Every row is re-solved, and compares each pose with the true pose at the pose's own time, where the live numbers compare each logged
pose with the true pose interpolated at the time it was logged. The same run so reads slightly differently live and re-solved: 6.3
against 6.2 cm here. A re-solve is also [close to the live solve, not identical](../using/logging-and-replay.md#two-ways-to-replay).

With exact timestamps, the setting can cost instead: re-solved with 0.003, the two runs above went from 2.05 to 2.02 cm RMS and from
1.94 to 2.38 cm.

### Solved again with the current library

The runs above, and the two [against WPILib's estimator](#against-wpilibs-estimator), were driven with a pre-release. Solving their
recorded inputs again shows what the current library makes of them. The odometry steps are the recorded ones, with the standard
deviations today's [default noise formula](../using/odometry.md#the-noise-formula) gives them.

| Run | Live, RMS (max) | Solved again, RMS (max) |
| --- | --- | --- |
| One tag measured | 0.94 cm (4.7 cm) | **0.55 cm** (2.0 cm) |
| No tag measured | 4.6 cm (7.1 cm) | **4.4 cm** (6.1 cm) |
| Far from the tags, first | 2.1 cm (6.4 cm) | **2.1 cm** (6.0 cm) |
| Far from the tags, repeated | 1.9 cm (5.3 cm) | **1.9 cm** (5.1 cm) |

Part of the lower maximum is how the two are measured: the solved poses are compared with the truth at their own time, as above.

These runs lean on the odometry, since the wheels slip on every hard acceleration and the tags are far or still being learned. They are
what the formula's noise per meter was chosen with, next to recorded matches: with 0.005 instead of the default 0.02, the four errors
are 1.3, 4.8, 3.0 and 2.9 cm.

### PhotonVision's simulated timestamps

PhotonVision's simulation renders a frame from the robot's pose at the frame's scheduled capture time, but stamps it with the time it
finishes processing it, less its latency: about 11 ms after the pose it shows, and anywhere from 0 to 20 ms. This is the simulation's
bookkeeping, not a model of a camera's timing. During a turn, 6.5 m from the tags, it put the tags 20 to 30 px from where the stamp's
pose puts them, which the localizer, its heading held by the gyro, read as the robot 16 to 21 cm to the side, and the pose jumped by up
to 17 cm within one loop. Shifting each frame of one such run to its true time took its corners' error against the truth from 3.1 to
0.44 px, and re-solving it so (with the pre-release), its RMS from 4.3 to 2.1 cm and its largest change within one loop from 14.5 to
2.7 cm.

Except for the runs below, the runs on this page stamp each frame with the time of the pose it was rendered from, and the
two-tag runs also run the simulated cameras at 1000 frames a second with no exposure time.

<details markdown="1">
<summary>Nearer the tags, and with PhotonVision's own stamps</summary>

These runs were stamped as PhotonVision's simulation stamps, so they show that artifact as well as the estimators. All are against the
true pose logged once a loop, and all were driven with the pre-release and its defaults. The first five rows come from the robot project's
own report, from 3 s; the rest are from 5 s after the localizer's first pose.

| Setup | GTSAMLocalizer, RMS | WPILib's estimator, RMS |
| --- | --- | --- |
| Nearest tags 3 to 5 m away, two cameras fore and aft, 0.25 px, wheels slipping a fixed 15% on hard accelerations with 1% noise | 3.8 cm | 3.5 cm |
| The same, without PhotonVision's simulated latency jitter | 5.5 cm | 5.2 cm |
| The same, with exact wheels | 4.2 cm | 3.1 cm |
| The same, with exact wheels, at a third of the speed | 1.4 cm | 1.3 cm |
| Facing a side wall from the middle of the field, only the front camera seeing two trench tags 5.5 to 7.3 m away and 7 m apart, 0.6 px, the fixed 15% slip | 1.8 cm | 2.2 cm |
| The same, with the wheels of the runs above (two runs) | 1.9 and 1.7 cm | 3.9 and 4.7 cm |
| The two tags of the runs above, with the library's defaults (two runs) | 4.7 and 4.5 cm | 17.8 and 17.0 cm |
| The same, with a corner standard deviation of 2 px and half the default gyro noise (two runs) | 3.8 and 4.4 cm | 17.4 and 15.9 cm |

In the first five, at the simulation's usual frame rates, the frames also lagged its own true pose in proportion to the robot's speed,
and GTSAMLocalizer's gate rejected about a quarter of them. In the four runs nearest the tags, the two estimators were within about a
centimeter of each other.

</details>

## Tracking

From `simulator/test/ScenarioTest.cpp`, on the default scenario:

| Test | Setup | Result |
| --- | --- | --- |
| `tracksTheRobotWhileOdometryAloneDrifts` | 30 s, wheels 2% long. | **0.50 cm** RMS, 2.2 cm max, heading within 0.21°, from 1 s. Odometry alone drifts 35 cm. |
| `lateFramesCorrectThePastWithoutLosingAccuracy` | 150 ms of camera latency, against 35 ms. | 0.37 cm RMS, against 0.25 cm. |
| `smallSlipIsCorrectedWithoutAReinit` | A 5 cm slip odometry cannot see. | Corrected without a reinit: 0.75 cm max from 1.5 s after it. |
| `convergesFromAWrongButUncertainReset` | A reset 64 cm and 15° off, with standard deviations that say so. | 0.97 cm max from 3 s. |
| `poseStaysOnTheFloor` | Odometry that reports noisy height, roll and pitch. | Every pose within 5 mm of the floor and 0.3° of level. |
| `framesOnBumpsAreUsedWithTheGyrosTilt` | 20 s with a bump every 3 s, each tilting the robot by up to 15° along it and 6° across it and raising it by 8 cm, with the [gyro's tilt](../using/odometry.md#ramps-and-bumps) on. | 0.25 cm RMS, 0.7 cm max, and none of 1,470 frames rejected. With the setting off, 314 frames are rejected. |
| `aGyroThatReadsHalfADegreeOffCostsLittle` | The gyro's tilt on, on a flat floor, with its roll and pitch both 0.5° off. | 0.27 cm RMS, and no frame rejected. |
| `theTiltGoesWithTimeOffsetsTimingNoiseAndMovingCameras` | The same bumps, with cameras 30 ms late and 4 ms of noise on their timestamps, both modeled. | 0.48 cm RMS, 1.9 cm max; 17 of 1,466 frames rejected. |
| `sameInputsGiveIdenticalResults` | The same run twice, with a reinit in it. | Bit-identical poses, covariances and frame decisions. |

## Uncertainty

| Test or run | Setup | Result |
| --- | --- | --- |
| `reportedUncertaintyMatchesTheRealError` | 2 minutes, every noise reported exactly. | 71.1% of the position errors, per axis, within one standard deviation, 96.5% within two (of 11,902; 68% and 95% expected). |
| The [uncertainty animation](../using/health-and-fallback.md#uncertainty)'s run | No frames for 8 s. | The error grew to 6.1 cm, and the truth stayed inside the 95% ellipse throughout. |
| `recoversAfterABlackoutWithDrift` | No frames for 8 s, wheels 5% long. | 1.9 cm RMS and 5.3 cm max from 5 s after the frames return. |

## Bad detections

| Test or run | Setup | Result |
| --- | --- | --- |
| `flippedDetectionsAreRejected` | One frame in five mirrored. | 309 frames rejected (the test requires 90% of the mirrored ones); 0.26 cm RMS. |
| `outlierCornersDoNotDragThePose` | One frame in three with a corner 8 px off. | 470 of 1,550 frames rejected; 0.25 cm RMS, 0.87 cm max. |
| `robustLossLimitsOutliersThatPassTheGate` | Half the frames with a corner 4 px off, small enough to pass the gate. | The robust loss removes about 80% of the extra error the outliers cause. |
| The [robustness animation](../understanding/how-it-works.md#4-the-gate)'s run | One frame in ten mirrored, one in three with a corner 40 px off. | 870 of 2,296 frames rejected; 0.25 cm RMS, 0.89 cm max. |

## Timing

From `simulator/test/ScenarioTest.cpp`:

| Test | Setup | Result |
| --- | --- | --- |
| `framesWithTimingNoiseAreAcceptedAndThePoseStaysSteadyWhenTheNoiseIsModeled` | 30 s turning back and forth at up to 1.2 rad/s, 5 to 7 m from the only four tags in view, with 8 ms of noise on every frame's timestamp. | With `captureTimeStandardDeviationSeconds` at 0.008: all 1,200 frames accepted, 0.48 cm RMS, and the error changing by at most 0.31 cm in one loop. At zero: 329 frames rejected, 1.28 cm RMS and 1.66 cm. Both from 2 s. |

## Recovery

From `simulator/test/ScenarioTest.cpp`. Each test requires the error to stay under 8 cm after the recovery; the max errors below are
over the same time.

| Test | Setup | Result |
| --- | --- | --- |
| `kidnappedStartInitializesFromCandidates` | No reset at all. | A pose from the first agreeing candidates; 0.97 cm max from 3 s. |
| `recoversQuicklyFromAPushTheOdometryDidNotSee` | The robot moved by 25 cm, 50 cm and 1 m, which odometry cannot see. | Recovered within 1.5 s; 0.59, 0.69 and 0.86 cm max after that. With the quick recovery off, 28 cm, 50 cm and 1.02 m over the same time. |
| `recoversQuicklyFromAResetToTheOtherAlliancesSide` | A confident reset to the same place on the other alliance's side, half a turn off. | Recovered after 0.55 s. |
| `recoversWhileAndAfterTheWheelsTurnInPlace` | The robot held in place for a second while its wheels drive on, with a recovery allowed every 0.2 s. | 1.1 cm max from 0.75 s after it ends. With the quick recovery off, 2.0 m. |
| `oneTagThatKeepsContradictingThePoseMovesIt` | A robot at rest in front of one tag, moved 40 cm from its layout pose. | The pose moves with the tag, once, within a second: one tag cannot tell this from a push. |
| `recoversWhileTheRobotStandsOnARamp` | A reset 2.2 m off, with the robot on a ramp of up to 15°, up to 13 cm above the floor, and the gyro's tilt on. | Recovered; 1.7 cm max from 3 s. With the setting off, no recovery on the ramp. |
| `recoversAfterACollisionMovesTheRobot` | A 58 cm shift odometry cannot see. | Recovered; 0.80 cm max from 8 s after the collision. |
| `wrongConfidentResetIsFixedByARequestedReinit` | A confident reset 2.2 m off, the quick recovery off; a reinit requested at 1 s. | Recovered at once; 0.97 cm max from 3 s. |
| `wrongConfidentResetIsFixedOnceLost` | The same reset, no request. | Recovered once LOST; 0.52 cm max from 8 s. |
| `wrongHeadingResetIsCorrectedByAReinit` | A reset 30°, 90° or 180° off in heading. | The heading corrected by the reinit; 0.54 cm max from 9 s, in all three. |
| `flippedSingleTagCandidatesAreRejectedByTheGyroHeading` | A confident reset 2.2 m off; single-tag candidates only, 95% of them the tag's flipped solution. | Recovered with the true ones; 0.54 cm max from 9 s. |
| `oneWrongCandidateDoesNotTriggerAReinit` | One wrong candidate, at (3, 3) on the field, during a blackout. | No reinit. |
| `singleTagCandidatesOfDifferentTagsStartAKidnappedRobot` | No reset, single-tag candidates only, up to 70% of them the tag's flipped solution. | Started at the right pose, once two tags' candidates agree. |
| `singleTagCandidatesOfOneTagCannotStartAKidnappedRobot` | No reset, and single-tag candidates of one tag. | Stays LOST, rather than lock onto a flipped solution. |
| `candidatesThatDisagreeWithTheirOwnCornersAreNotTrusted` | Candidates that agree with each other but are 8° off. | Not trusted; stays LOST. |

## Learning the field

From `simulator/test/EstimationScenarioTest.cpp`. Learned maps are compared with the true field after removing the whole map's x, y and
yaw, which a map learned against the layout's average cannot know (see [gauges](../using/learning.md#gauges)).

| Test | Setup | Result |
| --- | --- | --- |
| `learnRecoversOneMisplacedTag` | `createLearn()`; one tag 5 cm and 2° off. | That tag learned to 2.5 mm and 0.13°. |
| `learnFullRecoversAShiftedAndTiltedField` | `createLearnFull()`; every tag moved up to 8 cm and 3° (about 7 cm RMS). | 32 tags to 2.8 mm RMS (5.9 mm max), heights to 1.0 mm, yaw within 0.27°. The robot: 0.69 cm RMS, against 8.6 cm with the official layout. |
| `learnFullWithTimingNoiseKeepsTheTagsOfAFrameTogether` | `createLearnFull()`; every tag moved up to 8 cm and 3°; 8 ms of noise on every frame's timestamp, set in `captureTimeStandardDeviationSeconds`. | 32 tags to 2.3 mm RMS (3.6 mm max), heights to 0.6 mm. The robot: 1.0 cm RMS. |
| `oneBadlyPlacedTagIsLearnedWithoutMovingTheOthers` | One tag 25 cm and 5° off. | Learned to 3.9 mm; the other 31 moved at most 8.7 mm. |
| `referenceTagWithAWrongHeightStillGivesTrueHeights` | A reference tag whose layout height is 5 cm wrong. | Every height right to 0.1 mm RMS. |
| `misplacedReferenceTagMovesTheWholeMap` | A reference tag 10 cm from where the layout has it. | The whole map moves with it, 9.9 cm: measure a reference tag, or use the average gauge. |
| `learnedMapLoadedAsFixedGivesAccurateMatches` | Learn, save, load with the tags fixed. | 0.60 cm RMS, against 0.25 cm with the true layout and 8.1 cm with the official one. |
| `freezingKeepsTheLearnedMapAndThePose` | Freeze the map mid-run. | Tags within 1.1 mm of their last learned values; 1.1 cm max after the freeze. |
| `learningGraphStaysBounded` | 2 minutes of `createLearnFull()`. | 133 variables early and late; 0.54 cm RMS. |

## Learning a robot

The localizer can also estimate its own cameras and wheels live (from `EstimationScenarioTest.cpp`); the offline calibration below is the
better tool for them.

| Test | Started from | Result |
| --- | --- | --- |
| `mountErrorIsRecovered` | A wrong camera mount. | Learned to 0.6 mm and 0.005°. |
| `mountAndTimeOffsetAreRecoveredTogether` | A wrong mount and a 15 ms time offset. | 0.5 mm and 0.006°; 15.0 ms. |
| `timeOffsetIsRecovered` | A 15 ms time offset. | 14.9 ms. |
| `intrinsicsErrorIsRecovered` | A focal length 1% off. | 0.017% off. |
| `odometryScaleIsRecovered` | Wheels 3% long. | A scale of 0.97047, against 0.97087. |

### Learning a camera's mount

A longer run of the first case (`mount-learning` in `tools/docs/DocsRuns.cpp`): 40 s on the default field, with one of the four cameras'
configured mounts 2.2 cm and 1.9° off, and the mount estimated with the default prior of 1 cm and 1°.

| Quantity | Result |
| --- | --- |
| The mount's angle | Within 0.3° after 0.1 s (four frames); 0.019° at the end. |
| The mount's position | Within 3 mm at 2.5 s, once the camera sees tags again after a gap; 1.8 mm at the end. |
| Its reported 1σ at the end | 0.9 mm and 0.018° (the square root of the summed variances). |
| The camera's frames | All 871 accepted. With the configured mount kept instead, all 871 are rejected by the gate. |
| The pose's error, RMS | 0.30 cm; 0.29 cm with the configured mount kept and the camera's frames rejected; 0.24 cm with the true mount. The other three cameras carry the pose; what the wrong mount costs is the camera. |

The position's error at the end is twice its reported 1σ: in this run the reported uncertainty of the mount is optimistic.

<figure>
<video controls autoplay loop muted playsinline src="../../media/learning-a-camera-mount.mp4"></video>
<figcaption>The first 10 s, at half speed.</figcaption>
</figure>

<figure>
<video controls autoplay loop muted playsinline src="../../media/advantagescope-mount-learning.mp4"></video>
<figcaption>The first 5 s in AdvantageScope, at a quarter speed, seen from beside camera 0: the camera where it really is (solid),
where the learned mount puts it (green) and where the configured mount does (red), each with a line along where that mount says the
camera looks.</figcaption>
</figure>

## Offline calibration

`gtsamcalibrator`'s own code, from `tools/test/`. The home logs are 60 s in front of one trusted tag, with two more tags no layout places;
the start mounts are 2.2 cm and 1.9° off.

| Test | Setup | Result |
| --- | --- | --- |
| `mountsAreRecoveredAgainstOneTrustedTag` | `cameras`, one home log. | Every mount to 0.3 to 1.4 mm and 0.006 to 0.023°; confirmed on the log's two halves. |
| `timeOffsetsAreRecoveredAgainstOneTrustedTag` | The same, with one camera 12 ms late and one 8 ms early. | Every time offset to 0.35 ms; every mount to 1.2 mm and 0.007°. |
| `aCameraThatMovedBetweenLogsIsNotConfirmed` | Two logs, with one camera knocked 1 cm and 1° between them. | That camera is not confirmed; the others are. |
| `theWheelScaleComesFromTurningInPlace` | `odometry`, spins in place, wheels 2% long. | A scale of 0.97973, against 0.98039: 0.07% off. |
| `oneCommandCalibratesTheWheelsThenTheCameras` | `robot`: a log of spins and a home log, wheels 2% long. | The scale within 0.1%; every mount to 1.3 mm and 0.015°. |
| `theFieldIsLearnedWithTheAverageGauge` | `tags`, on a field 3.4 cm RMS off its layout. | 0.5 mm RMS, once the whole map is moved onto the real field. |
| `theFieldIsLearnedWithAReferenceTag` | The same, with a reference tag. | 2.8 mm RMS, as it is. |
| `everythingIsCalibratedFromFieldLogs` | `all`, on field logs: the tags a few centimeters off, every mount off, one camera 8 ms late, wheels 2% long. | 31 tags to 2.7 mm RMS; every mount to 0.6 mm and 0.027°; every time offset to 0.53 ms. The 4 cameras and 7 tags estimated on both halves confirmed; the other 24 tags not checked, as only one half estimated them well. |
| `theFormulaIsRecoveredAndAUselessSignalIsDropped` | `--fit-noise`, on 5 minutes of odometry whose real noise follows the formula with known values; started half again too large, and with a gain for a signal that does not matter. | The translation floor, the value per square root of a meter, the residual gain and the collision factor within 0.6 of their standard deviations (14%); the rotation floor 35% high (1.6 standard deviations) and the value per square root of a radian half its true one (1.2 standard deviations), which trade off with each other; the useless gain dropped. The recommended value per square root of a meter is then the library's default, which is above the fitted one. |
| `valuesFittedAtOneOdometryRateDescribeAnother` | `--fit-noise` on 3 minutes of the same odometry at 250 Hz, then its values used for 3 minutes at 50 Hz. | The mean squared error at 50 Hz is 0.73 to 0.84 of the one the values predict (1 when they are right; under 1 when they are too large), over windows of 0.5, 1 and 2 s. |

### Calibrating a camera's mount

The first test's setup, run once (`calibration` in `tools/docs/DocsRuns.cpp`): a 60 s home log, with camera 0's configured mount 2.2 cm
and 1.9° off the true one, calibrated with `gtsamcalibrator cameras`, then evaluated with each mount against the trusted tag alone.

| | Configured mount | Calibrated mount |
| --- | --- | --- |
| Error from the true mount | 2.2 cm and 1.94° | 1.1 mm and 0.012° |
| Camera 0's predicted corners against the detected ones, RMS over 269 frames | 25.1 px | 0.48 px |
| The tags camera 0 sees, 1.1 to 3.2 m away, placed on the field from the robot's pose through the mount | 6.5 cm off on average, up to 10.4 cm | 1.5 mm, up to 1.8 mm |

An error in a mount's angle moves everything the camera sees by the angle times the distance: 1.9° is 3.4 cm for every meter to the
tag. The last row places each tag from the camera's true view of it, without detection noise, so it shows the mount's error alone.

<figure>
<video controls autoplay loop muted playsinline src="../../media/calibrating-a-camera.mp4"></video>
<figcaption>Every frame in which camera 0 saw the trusted tag: the corners predicted with the configured mount (red) and with the
calibrated one (green), against the detected corners (blue).</figcaption>
</figure>

## What simulation does not model

- **Lenses:** the simulated cameras follow their lens model exactly, and the C++ simulator's default lens is 70° wide with little
  distortion. A real calibration has its own error, which the localizer can only
  absorb as noise or [estimate](../using/learning.md).
- **Detection:** corner noise is Gaussian. Motion blur, rolling shutter, exposure, glare and partly hidden tags are not simulated.
- **Timing:** timestamps are exact except where a run says otherwise, and a camera's time offset is a constant; real clocks can
  drift. PhotonVision's simulation has a timestamp artifact of its own (see
  [PhotonVision's simulated timestamps](#photonvisions-simulated-timestamps)).
- **The robot and the floor:** the floor is flat but for the bumps of the gyro tilt's tests, odometry's errors follow simple models, and the slips and collisions are injected
  ones. Real wheels scrub, skid and bounce in ways no test here reproduces. In the C++ simulator the wheels are far better than real ones
  unless a test adds an error, and its default drive is gentle (under 2 m/s² and 1.2 rad/s), so timing errors cost less there than in
  a match.
- **The field:** the tags are rigid and flat, and nothing blocks the view except the field's own walls in PhotonVision's simulation.
- **Compute:** a simulated run is not slowed by the robot controller; see [performance](performance.md).
