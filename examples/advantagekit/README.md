# AdvantageKit example

AdvantageKit's TalonFX swerve template, with the vision subsystem of AdvantageKit's vision template, and GTSAMLocalizer behind an IO
layer. The template's own files keep their headers; the changes for the localizer are marked in them with `GTSAMLocalizer`. The
template's NavX gyro option is left out, with its Studica vendordep; a robot with a NavX can add both back from the template.

- `subsystems/localizer/Localizer.java` builds every batch on the robot loop's thread from logged inputs: the template's odometry samples
  (timestamped by its odometry thread) and each camera's raw tag corners, pose solves and calibration, which `VisionIOPhotonVision` now
  logs too. So a replay rebuilds the same batches.
- `LocalizerIO` logs the runner's status, with the newest result's bytes, as an input. `LocalizerIOReal` runs `GTSAMAsyncRunner`; in a
  replay, `LocalizerIOReplay` reads the logged status, so the replay is exact.
- With `LocalizerConstants.SHOULD_RESOLVE_IN_REPLAY`, a replay also solves the rebuilt batches again with `GTSAMInlineRunner`, and logs
  those results under `Localizer/Resolved`, next to the logged ones: a way to try new settings on a real log. With
  `RESOLVE_BATCH_FILE_PATH` set, it also writes a batch file for `gtsamcalibrator`.
- `Drive.getPose()` is the localizer's pose while `GTSAMFallbackPolicy` says it is usable, and the template's estimator's otherwise.
- `Drive.periodic` runs before `Vision.periodic`, so each batch carries the frames read in the previous loop. A frame still attaches at
  its own capture time, so this costs one loop of correction latency, not accuracy, and a replay runs in the same order.

In simulation (`Constants.simMode = SIM`), the cameras render from the wheels' own odometry, which is where the simulated robot really is.
To replay a log, set `simMode` to `REPLAY`.
