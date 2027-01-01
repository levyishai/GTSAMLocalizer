# Basic example

The shortest correct use of GTSAMLocalizer on CTRE's generated swerve with PhotonVision cameras.

- `localization/Localization.java`: the drivetrain's telemetry callback, on its odometry thread, turns each sample into an odometry step
  with `GTSAMOdometryStepBuilder`; once per robot loop, the steps, every camera's new frames and any pose reset go into one batch for
  `GTSAMAsyncRunner`, and the newest pose comes back.
- `localization/LocalizationCamera.java`: one PhotonVision camera's raw tag corners, and its pose solves, multi-tag or single-tag, as pose
  candidates.
- `localization/LocalizationConstants.java`: the cameras' names, mounts and time offsets, and the wheel scale. Set them to your robot's.

The gyro's pitch and roll tilt the cameras with the robot. Check their signs once in Phoenix Tuner X: with the robot's nose lifted the pitch
must be negative, and with its left side lifted the roll must be positive.

The pose is on the dashboard as `Localization/Field`, and `Localization.getHealth()` says how far to rely on it. The localizer starts once
every camera has reported its calibration, or after 10 seconds with those that have, and starts again when another one does. The pose is
reset at the start of autonomous (`RobotContainer.AUTONOMOUS_START_POSE`).

There is no simulation here; the [advanced example](../advanced/) has it. There is no second estimator either, which most robots probably do
not need.
