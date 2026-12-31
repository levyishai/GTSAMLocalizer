# Examples

Three complete robot projects, each a swerve drive on CTRE's Phoenix 6 with PhotonVision cameras. The documentation's
[examples page](https://levyishai.github.io/GTSAMLocalizer/getting-started/examples/) describes each one.

| Folder | Shows |
| --- | --- |
| [`basic/`](basic/) | The shortest correct use: odometry from the drivetrain's odometry thread, frames from the cameras, a reset, the pose. |
| [`advanced/`](advanced/) | Simulation, the odometry's quality signals, the pose now, the localizer's health, learning the field and saving it as a layout, learning the cameras' mounts, solving on a coprocessor; a test that drives the simulated robot. |
| [`advantagekit/`](advantagekit/) | AdvantageKit's TalonFX swerve template, with the advanced example's features behind an IO layer, and a fallback to the template's own estimator: an IO that solves on the robot, one that solves on a coprocessor, and both replay modes; tests of the IO layer. |

Open a folder in WPILib's VS Code and build it once with an internet connection. Each example's `vendordeps/GTSAMLocalizer.json` is
the release it was last updated to; `scripts/update-example-vendordeps.py` sets them to another.

The examples here are for the library as it is on this branch, and may use names the newest release does not have yet: to start a robot
project, copy the example attached to a [release](https://github.com/levyishai/GTSAMLocalizer/releases), which fits that release.

## Files from other projects

- `generated/TunerConstants.java` in every example is the file CTRE's Tuner X generates, for a generic robot, as AdvantageKit's
  TalonFX swerve template ships it (BSD, see each example's `AdvantageKit-License.md`). In `basic/` and `advanced/` it is changed only to
  create the example's drivetrain. Replace it with your robot's.
- The AdvantageKit example is AdvantageKit's TalonFX swerve template with the vision subsystem of AdvantageKit's vision template; its
  files, the Gradle build and `Main.java` included, keep their copyright headers, and the changes for the localizer are marked in them.
- In `basic/` and `advanced/`, the Gradle build and `Main.java` follow WPILib's templates (BSD, see `WPILib-License.md`).
- The Gradle wrapper (`gradlew`, `gradlew.bat`, `gradle/wrapper/`) is Gradle's, under the Apache License 2.0.

Everything else in the examples is under the BSD 3-Clause License, which each example includes as `GTSAMLocalizer-Example-License.md`, so
it can be copied into any robot project. The library itself is under the Mozilla Public License 2.0.
