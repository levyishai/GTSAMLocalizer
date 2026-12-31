# AdvantageKit example

AdvantageKit's TalonFX swerve template, with the vision subsystem of AdvantageKit's vision template, and GTSAMLocalizer behind an IO
layer. The template's own files keep their headers; the changes for the localizer are marked in them with `GTSAMLocalizer`. The
template's NavX gyro option is left out, with its Studica vendordep; a robot with a NavX can add both back from the template.

- `subsystems/localizer/Localizer.java` builds every batch on the robot loop's thread from logged inputs: the template's odometry samples
  (timestamped by its odometry thread) and each camera's raw tag corners, pose solves and calibration, which `VisionIOPhotonVision` now
  logs too. So a replay rebuilds the same batches.
- `LocalizerIO` logs the runner's status, with the newest result inside, as one input: `RunnerStatus` is a WPILib protobuf type, so
  AdvantageScope shows its fields. `LocalizerIOReal` runs `GTSAMAsyncRunner`; in a replay, `LocalizerIOReplay` reads the logged
  status, so the replay is exact.
- **A coprocessor**: with `LocalizerConstants.SHOULD_USE_COPROCESSOR` set, `RobotContainer` creates `LocalizerIOCoprocessor` instead of
  `LocalizerIOReal`, on a real and on a simulated robot. It runs `GTSAMCoprocessorRunner`, so a coprocessor running the
  `gtsamlocalizer-coprocessor` program solves instead of the robot. It logs the same inputs as `LocalizerIOReal`, so both replay modes
  read its logs unchanged. The documentation's [coprocessor page](https://levyishai.github.io/GTSAMLocalizer/using/coprocessor/) has
  the program's installation, and how to run it against the simulation.
- **A Limelight**: `VisionIOLimelight` reads a Limelight that runs its own software, in place of a `VisionIOPhotonVision`. It has never
  run with a real Limelight, and Limelight does not document everything it relies on: its Javadoc lists what to turn on in the web
  interface, where the calibration file goes (`src/main/deploy/limelight/<name>.cal`), what is not certain, and how to check it. A
  Limelight that runs PhotonVision uses `VisionIOPhotonVision` as any other camera.
- **Quality signals**: `GyroIOPigeon2` also logs the Pigeon's pitch, roll and horizontal acceleration, sampled on the template's
  odometry thread with the yaw. They go to the step builder with the odometry samples, so collisions and tipping are flagged, in a
  replay too (`Localizer/WasCollisionDetected`). The simulated robot has no gyro IO, so it passes none.
- **Learning the field**: with `LocalizerConstants.SHOULD_LEARN_FIELD` set, the localizer learns where the field's tags really are, and the
  dashboard's `Localizer/Save Layout` button saves them as a WPILib field layout, `gtsam/learned-layout.json` in the robot's operating
  directory. To use it, copy that file, or `gtsamcalibrator`'s `layout.json`, to `src/main/deploy/gtsam/layout.json`, deploy with the
  switch off, and give PhotonVision the same file. The tag poses being learned are logged as `Localizer/Map/TagPoses`, for
  AdvantageScope's 3D field, with their IDs and how far each has moved.
- **Calibrated values**: the cameras' mounts and time offsets are in `VisionConstants`, and the wheel scale is
  `LocalizerConstants.ODOMETRY_SCALE`.
- **Warnings**: the localizer's warnings about its config are a logged input, and `Localizer` reports each one to the Driver Station, in a
  replay too.
- **Camera mounts**: with `LocalizerConstants.SHOULD_LEARN_CAMERA_MOUNTS` set, the localizer learns every camera's mount and time
  offset as the robot drives, and the dashboard's `Localizer/Save Calibration` button writes them, with their standard deviations, to
  `gtsam/calibration.json` in the robot's operating directory.
- With `LocalizerConstants.SHOULD_RESOLVE_IN_REPLAY`, a replay also solves the rebuilt batches again with `GTSAMInlineRunner`, and logs
  those results under `Localizer/Resolved`, next to the logged ones: a way to try new settings on a real log. With
  `RESOLVE_BATCH_FILE_PATH` set, it also writes a batch file for `gtsamcalibrator`.
- `Drive.getPose()` is the localizer's pose, brought forward to the newest odometry by `GTSAMSmartPoseProvider`, while
  `GTSAMFallbackPolicy` says it is usable, and the template's estimator's otherwise. The fallback is optional, and most robots probably do
  not need it. `Localizer/Pose` logs the pose brought forward
  whether it is used or not, so it lines up with `Odometry/Estimator` in AdvantageScope.
- The dashboard's `Localizer/Use Localizer` switch turns the localizer's pose off, for the template's estimator alone. It is read
  through AdvantageKit's `LoggedNetworkBoolean`, so a replay sees the value the robot saw.
- `Drive.periodic` runs before `Vision.periodic`, so each batch carries the frames read in the previous loop. A frame still attaches at
  its own capture time, so this costs one loop of correction latency, not accuracy, and a replay runs in the same order.

In simulation (`Constants.simMode = SIM`), the cameras render from the wheels' own odometry, which is where the simulated robot really is.
To replay a log, set `simMode` to `REPLAY`.

`./gradlew test` checks the IO layer without a robot: the gyro's signals reach the step builder and flag a collision, the Pigeon's IO
samples them with the yaw on Phoenix's simulated device, the Limelight's IO reads results in the form a Limelight publishes them, the
inputs pass through an AdvantageKit log table unchanged, `LocalizerIOReal` reports the localizer's warnings, and `LocalizerIOCoprocessor`
reports a stall, which the fallback policy acts on, while no coprocessor answers.
