# Advanced example

Everything in the [basic example](../basic/), and what a competition robot needs around it.

- **Simulation** (`simulation/VisionSimulation.java`): Phoenix's drivetrain simulation and PhotonLib's camera simulation. The simulated
  robot really drives 2% farther than its wheels report, so its odometry drifts and the cameras have something to correct. Run it with
  **WPILib: Simulate Robot Code**, and open AdvantageScope on the simulator: `Localization/TruePose`, `LocalizerPose`, `DrivetrainPose`
  and `RobotPose` are published to NetworkTables.
- **Fallback** (optional; most robots probably do not need it): the drivetrain's own estimator keeps running, fed with the cameras' multi-tag pose solves, and `GTSAMFallbackPolicy`
  picks the pose the robot uses each loop (`Localization.getRobotPose()`). The dashboard's `Localization/Use Localizer` switch turns the
  localizer's pose off, for the drivetrain's estimator alone.
- **Quality signals**: the Pigeon's pitch, roll and acceleration go to the step builder, so collisions and tipping are flagged.
- **The pose now**: `GTSAMSmartPoseProvider` brings the newest result forward to the newest odometry.
- **Maps**: the localizer starts from `src/main/deploy/gtsam/map.txt` when it exists, and the dashboard's `Localization/Save Map` button
  saves what it learned (with `LocalizationConstants.SHOULD_LEARN_FIELD` set) to `gtsam/learned-map.txt` in the robot's operating
  directory. To use it, copy that file to `src/main/deploy/gtsam/map.txt` and deploy. While it learns, the tag poses are published as
  `Localization/LearnedTagPoses`, for AdvantageScope's 3D field.
- **A camera that was hit**: a dashboard alert names cameras that are turned on their mounts.
- **Warnings**: the localizer's warnings about its config and map, such as a map it cannot read, are reported to the Driver Station.
- **Camera mounts**: with `LocalizationConstants.SHOULD_LEARN_CAMERA_MOUNTS` set, the localizer learns every camera's mount and time
  offset as the robot drives, and the dashboard's `Localization/Save Calibration` button writes them, with their standard deviations, to
  `gtsam/calibration.json` in the robot's operating directory.
- **A coprocessor**: with `LocalizationConstants.SHOULD_USE_COPROCESSOR` set, a coprocessor running the `gtsamlocalizer-coprocessor`
  program solves instead of the robot, through `GTSAMCoprocessorRunner`. The documentation's
  [coprocessor page](https://levyishai.github.io/GTSAMLocalizer/using/coprocessor/) has its installation, and how to run it against
  the simulation.

`./gradlew test` runs `LocalizationSimulationTest`: the simulated robot drives 3 m sideways in real time, and the localizer must find it
from the cameras' pose solves and end within 3 cm of it, while the wheels alone end about 6 cm off.
