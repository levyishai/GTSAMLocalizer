# Basic example

The shortest correct use of GTSAMLocalizer on CTRE's generated swerve with PhotonVision cameras.

- `localization/Localization.java`: the drivetrain's telemetry callback, on its odometry thread, turns each sample into an odometry step
  with `GTSAMOdometryStepBuilder`; once per robot loop, the steps, every camera's new frames and any pose reset go into one batch for
  `GTSAMAsyncRunner`, and the newest pose comes back.
- `localization/LocalizationCamera.java`: one PhotonVision camera's raw tag corners, and its multi-tag pose solve as a pose candidate.
- `localization/LocalizationConstants.java`: the cameras' names and mounts. Set them to your robot's.

The pose is published through WPILib's `Telemetry`, as the field `Localization/Field`, for a dashboard or AdvantageScope. The localizer starts once every camera has reported its calibration, and the
pose is reset at the start of autonomous (`RobotContainer.AUTONOMOUS_START_POSE`).

There is no simulation, other estimator or fallback here; the [advanced example](../advanced/) has them.
