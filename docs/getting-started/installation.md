# Installation

## Requirements

- A Java robot project on **WPILib 2026** (GradleRIO 2026.2.1 or newer within 2026).
- Cameras on **PhotonVision**, each calibrated at the resolution it runs. The localizer uses each frame's raw tag corners and the camera's
  calibration (its camera matrix and 8 distortion coefficients), both of which PhotonLib reports.
- Odometry that gives the robot's motion between two times. Swerve robots can use the library's
  [step builder](../using/odometry.md#the-step-builder).

The native library ships for these platforms:

| Platform | Needs | Use |
| --- | --- | --- |
| RoboRIO (2026) | | On the robot. |
| Windows x64 | | Robot simulation and log replay on a computer, and the [`gtsamcalibrator`](../calibration/gtsamcalibrator.md) tool. |
| Linux x64 | glibc 2.35 or newer, as on Ubuntu 22.04 | The same, on a Linux computer. |
| macOS, Apple silicon or Intel | macOS 13.3 or newer | The same, on a Mac, as one universal library. |

CI tests every release on Windows, on Ubuntu 22.04 and on macOS 15 with Apple silicon, where the C++ tests of the Intel build also
run, through Rosetta. The RoboRIO library is tested under emulation.

## Install the vendordep

In VS Code, run **WPILib: Manage Vendor Libraries**, choose **Install new library (online)**, and enter the address of the version you
want:

**The newest full release:**

```
https://levyishai.github.io/GTSAMLocalizer/GTSAMLocalizer.json
```

**A specific version, or a pre-release:**

```
https://levyishai.github.io/GTSAMLocalizer/vendordeps/GTSAMLocalizer-<version>.json
```

For example `GTSAMLocalizer-26.0.0-alpha-1.json`. Every version is listed on the
[releases page](https://github.com/levyishai/GTSAMLocalizer/releases), with its vendordep attached.

> [!NOTE]
> Until the first full release, only pre-releases exist: install one by its version's address. The releases page lists them.

Then build the project once with an internet connection, so Gradle downloads the library. To check that the native library loads, run the robot simulation
and read `runner.getStatus().faultCode()` after `start`: a localizer that cannot load its native library reports `NATIVE_LIBRARY_UNAVAILABLE`
there instead of throwing. Log `GTSAMLocalizerVersion.VERSION` too, so every log says which version ran.

## Versions and updates

Versions follow the FRC season: `<year>.<minor>.<patch>`, where the year is WPILib's (`26` for 2026), as in `26.0.2`. Pre-releases add
`-alpha-<n>`, `-beta-<n>` or `-rc-<n>`, as in `27.0.0-beta-1`.

WPILib's **Check for updates (online)** looks at the address in the vendordep's `jsonUrl`:

- a full release is offered the newest full release of its season;
- a pre-release is offered the newest version of its season of any kind, so a team on a beta gets the next beta, and then the full
  release.

No vendordep is ever offered another season's version, which needs that season's WPILib. See [Versions and releases](../reference/versions.md)
for the details and the changes in each release.

## A version you built yourself

To use a library you built from source (see the repository's README), run `scripts/PublishLocal.ps1` on Windows. It builds the Windows
and RoboRIO libraries and publishes them to your local Maven repository (`~/.m2`). Copy `java/build/vendordep/GTSAMLocalizer.json` into
the robot project's `vendordeps` folder, and add `mavenLocal()` to the repositories in its `build.gradle`.
