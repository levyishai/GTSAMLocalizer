# Advanced example

Everything in the [basic example](../basic/), and what a competition robot needs around it. In `localization/`:

| Class | What it does |
| --- | --- |
| `Localization` | One loop: reads the localizer's newest result and hands it the loop's batch. Start here. |
| `OdometryReader` | Turns the drivetrain's samples into odometry steps, on its odometry thread. |
| `LocalizationCamera` | Reads one PhotonVision camera's tag corners and pose solves. |
| `LocalizerConfigFactory` | Makes the localizer's config from the constants and the cameras' calibrations. |
| `LearnedValuesSaver` | The dashboard buttons that save what was learned. |
| `LocalizationDashboard` | Publishes the pose, the health and the learned tags. |
| `LocalizationConstants` | What to set to your robot's: the cameras' names, mounts and time offsets, the wheel scale, and the switches below. |

- **Simulation** (`simulation/VisionSimulation.java`): Phoenix's drivetrain simulation and PhotonLib's camera simulation. The simulated
  robot really drives 2% farther than its wheels report, so its odometry drifts and the cameras have something to correct. Run it with
  **WPILib: Simulate Robot Code**, and open AdvantageScope on the simulator: the
  simulated robot's true pose (`Localization/TruePose`) and the localizer's (`Localization/Pose`) are published to NetworkTables.
- **The pose**: `Localization.getPose()` is the localizer's, and `Localization.getHealth()` says how far to rely on it. There is no second
  estimator, which most robots probably do not need; the documentation's
  [fallback section](https://levyishai.github.io/GTSAMLocalizer/using/health-and-fallback/#fallback) shows how to keep one.
- **Faults**: a localizer that faulted is started again, normally at most twice, at the pose the robot had. `Localization/Health` and
  the reason of a fault, `Localization/Fault`, are on the dashboard, and the localizer's warnings about its config go to the Driver Station.
- **Quality signals**: the Pigeon's pitch, roll and acceleration go to the step builder, so collisions and tipping are flagged.
- **The pose now**: `GTSAMSmartPoseProvider` brings the newest result forward to the newest odometry.
- **Learning the field**: with `LocalizationConstants.SHOULD_LEARN_FIELD` set, the localizer learns where the field's tags really are, and
  the dashboard's `Localization/Save Layout` button saves them as a WPILib field layout, `gtsam/learned-layout.json` in the robot's
  operating directory. To use it, copy that file, or `gtsamcalibrator`'s `layout.json`, to `src/main/deploy/gtsam/layout.json`, deploy with
  the switch off, and give PhotonVision the same file. While it learns, the tag poses are published as `Localization/LearnedTagPoses`, for
  AdvantageScope's 3D field.
- **Camera mounts**: with `LocalizationConstants.SHOULD_LEARN_CAMERA_MOUNTS` set, the localizer learns every camera's mount and time
  offset as the robot drives, and the dashboard's `Localization/Save Calibration` button writes them, with their standard deviations, to
  `gtsam/calibration.json` in the robot's operating directory.
- **A coprocessor**: with `LocalizationConstants.SHOULD_USE_COPROCESSOR` set, a coprocessor running the `gtsamlocalizer-coprocessor`
  program solves instead of the robot, through `GTSAMCoprocessorRunner`. The documentation's
  [coprocessor page](https://levyishai.github.io/GTSAMLocalizer/using/coprocessor/) has its installation, and how to run it against
  the simulation.

`./gradlew test` runs `LocalizationSimulationTest`: the simulated robot drives 3 m sideways in real time, and the localizer must find it
from the cameras' pose solves and end within 3 cm of it, while the wheels alone end about 6 cm off.
