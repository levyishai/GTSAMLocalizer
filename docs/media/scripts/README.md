# The documentation's animations

Every animation on the documentation site is drawn from a simulated run by a script in this folder, so each one can be made again, and
checked against its run.

## Requirements

- Python 3.10 or newer, with `pip install matplotlib numpy` (and `robotpy-wpiutil` to read or write a WPILib data log:
  `extract_run.py` and `mount_learning_wpilog.py`).
- ffmpeg, on the `PATH`.
- For the C++ simulator's runs, the library built with its tests (see the repository's README), which builds
  `gtsamlocalizer_docs_runs`.

Run the scripts from this folder. Each prints the numbers its animation shows; the renderers take `--preview <time>`, which writes a
single still instead of the video, to an output name that ends in `.png`.

## From the C++ simulator

`tools/docs/DocsRuns.cpp` runs each scenario and writes what its animation draws as CSV files. The runs are deterministic, so the
same build gives the same files.

With the program from the `msvc` preset's build, and the runs written into the (ignored) build folder, in a Windows command prompt
(the other commands on this page run in any shell; `%RUNS%` in them is this folder):

```
set EXPORT=..\..\..\build\msvc\tools\docs\RelWithDebInfo\gtsamlocalizer_docs_runs.exe
set RUNS=..\..\..\build\media-runs
%EXPORT% recovery %RUNS%\recovery
%EXPORT% robustness %RUNS%\robustness
%EXPORT% uncertainty %RUNS%\uncertainty
%EXPORT% calibration %RUNS%\calibration
%EXPORT% mount-learning %RUNS%\mount-learning

python render_recovery.py %RUNS%\recovery ..\recovering-from-a-collision.mp4
python render_robustness.py %RUNS%\robustness ..\rejecting-bad-detections.mp4
python render_uncertainty.py %RUNS%\uncertainty ..\pose-uncertainty.mp4
python render_calibration.py %RUNS%\calibration ..\calibrating-a-camera.mp4
python render_mount_learning.py %RUNS%\mount-learning ..\learning-a-camera-mount.mp4
```

| Animation | Scenario |
| --- | --- |
| `recovering-from-a-collision.mp4` | The default field and cameras, no start reset, and a 0.58 m shift of the robot at 6 s that odometry does not see. |
| `rejecting-bad-detections.mp4` | One frame in ten mirrored (each tag's left and right corners swapped), one in three with a corner 40 px off. |
| `pose-uncertainty.mp4` | No frames from 5 s to 13 s. |
| `calibrating-a-camera.mp4` | A 60 s home log (one trusted tag), camera 0's configured mount 2.2 cm and 1.9° off; the cameras calibrated, then the log evaluated with the configured and the calibrated mounts against the trusted tag alone. |
| `learning-a-camera-mount.mp4` | The default field and cameras for 40 s, camera 0's configured mount 2.2 cm and 1.9° off: once with the mount estimated (reported every 0.1 s), once with the wrong mount kept, once with the true mount. The animation shows the first 10 s at half speed. |

## From PhotonVision's simulation

These come from a robot project running GTSAMLocalizer beside WPILib's `SwerveDrivePoseEstimator` (fed with PhotonVision's pose solves)
in PhotonVision's simulation, for 90 s, on a field whose every tag is moved from the official layout by 5.8 cm and 1.4° on average
(6.5 cm RMS, up to 14 cm and 3.2°), with wheels that read 2% long and slip. Both estimators are given the official layout;
GTSAMLocalizer learns the field as it drives (`createLearnFull()`), with the average gauge in one run and one tag measured in the other,
where that tag sits exactly at its layout's x, y and yaw (the only difference between the two fields). The logs are 10 MB each, so
`../runs/` keeps the series the animations draw, extracted with `extract_run.py`:

```
python render_comparison.py ../runs/photonvision-reference-tag.npz ../comparison-reference-tag.mp4 --title "A field whose tags are off the layout by 6 cm and 1.4° on average; one tag measured" --gif ../comparison.gif
python render_comparison.py ../runs/photonvision-average-gauge.npz ../comparison-average-gauge.mp4 --title "The same field, no tag measured: the learned map is pinned by the layout's average"
python render_learning.py ../runs/photonvision-reference-tag.npz ../learning-the-field.mp4 --title "Learning the field while driving, with one tag measured"
```

To extract a new run from a log, name the entries that hold each series (see `python extract_run.py --help`).

The other runs in `../runs/` are of the same robot project far from the tags, on a field built exactly to its layout, with the settings
on the [simulation results](../../results/simulation.md#far-from-the-tags) page. They also hold the wheels' own pose:

| File | Run | True pose kept |
| --- | --- | --- |
| `photonvision-far-two-tags.npz` | Two tags, two cameras: the first run. | At each odometry sample |
| `photonvision-far-two-tags-repeat.npz` | The same settings, run again. | At each odometry sample |
| `photonvision-far-two-tags-jitter.npz` | The same, with each frame's stamp 8 ms off at random. | At each odometry sample |
| `photonvision-far-tags.npz`, `photonvision-far-tags-repeat.npz` | The far trench tags, one camera: one run, and the same settings again. | Once a loop |

Their tags come from a layout file: `2026-rebuilt-welded.json`, from WPILib's apriltag library, and for the two-tag runs a copy of it
with only tags 29 and 30 kept (`two-tags.json`). The robot project logs the true pose at each odometry sample once a loop, with the
samples' times. Each entry is the robot project's:

```
python extract_run.py <log.wpilog> ../runs/photonvision-far-two-tags.npz --truth-samples-key <true poses> --truth-sample-times-key <their times> --estimate-key <GTSAMLocalizer's pose> --other-key <WPILib's estimator's pose> --wheels-key <the wheels' pose> --tags-layout two-tags.json
python extract_run.py <log.wpilog> ../runs/photonvision-far-tags.npz --truth-key <true pose> --estimate-key <GTSAMLocalizer's pose> --other-key <WPILib's estimator's pose> --wheels-key <the wheels' pose> --tags-layout 2026-rebuilt-welded.json
python render_comparison.py ../runs/photonvision-far-two-tags.npz ../comparison-far-tags.mp4 --title "Two tags, 6 to 7 m away; everything calibrated; wheels that slip" --view -0.5 8.0 -0.4 4.4 --speed 1.5 --hide-wheels
```

`render_comparison.py` prints each run's RMS and max errors, which are the live numbers on the results page.

## In AdvantageScope

Three videos are AdvantageScope 26's 3D Field tab replaying a log, recorded at real speed and cropped to the 3D view, with the legend
and any table added by ffmpeg. The true pose is the robot; GTSAMLocalizer's pose, or what it learned, is green, and WPILib's
estimator's pose, or a wrong value, is red.

| Video | Log | Field | Camera at, looking at (m, field coordinates) | Played |
| --- | --- | --- | --- | --- |
| `advantagescope-far-tags.mp4` | The first two-tag run's | Evergreen | (10.6, 2.6, 3.4), (3.4, 1.3, 0) | 1.5 times faster |
| `advantagescope-comparison.mp4` | The one-tag-measured run's | 2026 | (3.4, 2.3, 2.9), (1.3, 5.0, 0.1) | 3 times faster |
| `advantagescope-mount-learning.mp4` | The mount-learning run's first 5 s, written four times slower | Evergreen | Orbiting the robot, beside camera 0 | As recorded |

The two PhotonVision recordings start after the run's pose resets, once every pose is in place and the robot is about to move.

- **Far tags:** the true pose as the 2026 KitBot, the two estimators' poses as ghosts, the two tags as AprilTags, and, as the robot's
  vision targets in cyan and yellow, the tag in each camera's pose solve for WPILib's estimator (the robot project logs one tag per
  camera, when the solve has one). The table of errors is drawn from the run's extract, matched to the recording by the moment the
  robot starts moving. `../advantagescope-far-tags.gif`, for the README, is the video's first 24 s at 10 frames a second, 800 px
  wide, in 96 colors.
- **Comparison:** the same robot and ghosts, the real tags as AprilTags, and the learned map's tag poses (a `Pose3d[]` entry the robot
  project logs) as axes.
- **Mount learning:** the C++ simulator's run, written as a WPILib data log:

    ```
    python mount_learning_wpilog.py %RUNS%\mount-learning %RUNS%\mount-learning\mount-learning.wpilog --slower 4 --seconds 5
    ```

    AdvantageScope shows a custom robot, a chassis with one camera on a post, whose camera is a separate component placed by a
    `Pose3d[]` entry, and a second robot model that is the camera alone, for the ghosts;
    `make_camera_robot.py <AdvantageScope's userAssets folder>` writes both. The tab shows `/MountLearning/TruePose` as that robot with
    `/MountLearning/TrueMount` as its camera; the same pose twice more as ghosts of the camera alone, with
    `/MountLearning/LearnedMount` and `/MountLearning/ConfiguredMount`; the three `/MountLearning/*Ray` entries as bold trajectories
    in blue, green and red; and the tags. The mounts' errors in the video are from `mount-estimates.csv`.

## Screenshots

`../calibrator-page.png`, in the calibrator reference: `gtsamcalibrator gui --no-browser` started in a folder holding the tools
tests' simulated home log (`home-calibration.batches`, written by `CamerasCalibrationTest`), and a `cameras` run with
`--output calibration`, captured from a browser window 1400 px wide and 1000 px high. The list of written files, which shows the
computer's own folders, is below that.

## Files

| File | What it is |
| --- | --- |
| `style.py` | The shared look: colors, the figure, titles and legends, the encoder. |
| `simulation.py` | Reads the docs-runs program's CSV files, and draws health, frame decisions and timelines. |
| `render_recovery.py`, `render_robustness.py`, `render_uncertainty.py`, `render_calibration.py`, `render_mount_learning.py` | Each draws one of the C++ simulator's animations from its run's folder. |
| `wpilog.py` | Reads AdvantageKit logs, for `extract_run.py`. |
| `extract_run.py` | Extracts from a log the series a PhotonVision run's animations draw, into a `.npz` file. |
| `render_comparison.py`, `render_learning.py` | Draw a PhotonVision run's animations from its extract. |
| `mount_learning_wpilog.py` | Writes the mount-learning run as a WPILib data log for AdvantageScope. |
| `make_camera_robot.py` | Writes the one-camera robot models that video shows, for AdvantageScope. |
