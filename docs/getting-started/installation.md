# Installation

## Requirements

- A Java robot project on **WPILib 2027** (GradleRIO 2027.1-1.0-beta or newer within 2027), which runs on SystemCore. For WPILib 2026 and
  the RoboRIO, use a [2026 version](../reference/versions.md#version-numbers) of the library.
- Cameras that report each tag's four corners, each with a calibration at the resolution it runs (a camera matrix and OpenCV's 8
  distortion coefficients). **PhotonVision** gives both through PhotonLib, and is what this site's pages, examples and tests use.
- Odometry that gives the robot's motion between two times. Swerve robots can use the library's
  [step builder](../using/odometry.md#the-step-builder).

The native library ships for these platforms:

| Platform | Needs | Use |
| --- | --- | --- |
| SystemCore | | On the robot. |
| Windows x64 | | Robot simulation and log replay on a computer, and the [`gtsamcalibrator`](../calibration/gtsamcalibrator.md) tool. |
| Linux x64 | glibc 2.38 or newer, which WPILib 2027 itself needs, as on Ubuntu 24.04 | The same, on a Linux computer. |
| macOS, Apple silicon or Intel | macOS 13.3 or newer | The same, on a Mac, as one universal library. |

CI tests every release on Windows, on Ubuntu 24.04 and on macOS 15 with Apple silicon, where the C++ tests of the Intel build also
run, through Rosetta. The SystemCore library is tested on another ARM64 computer, in Debian 13, the system that SystemCore's is made
from. It has not run on a SystemCore yet.

The vendordep has no native library for Linux ARM64 computers other than SystemCore, so robot simulation does not run there. What ships for it is the
[coprocessor program](../using/coprocessor.md), a separate download that solves for robot code on an ARM64 coprocessor.

## Install the vendordep

In VS Code, run **WPILib: Manage Vendor Libraries**, choose **Install new library (online)**, and enter the address of the version you
want:

**The newest 2027 version**, pre-releases included:

```
https://levyishai.github.io/GTSAMLocalizer/vendordeps/2027/GTSAMLocalizer-prerelease.json
```

**The newest full release** of any season:

```
https://levyishai.github.io/GTSAMLocalizer/GTSAMLocalizer.json
```

Until the first full 2027 release, this address holds a 2026 version, which a WPILib 2027 project cannot install.

**A specific version:**

```
https://levyishai.github.io/GTSAMLocalizer/vendordeps/GTSAMLocalizer-<version>.json
```

For example `GTSAMLocalizer-2027.0.0-alpha-1.json`. Every version is listed on the
[releases page](https://github.com/levyishai/GTSAMLocalizer/releases), with its vendordep attached.

**The development build** (the newest commit of the main branch):

```
https://levyishai.github.io/GTSAMLocalizer/vendordeps/GTSAMLocalizer-dev.json
```

> [!WARNING]
> A development build is tested by CI only, and may break or change with the next commit: use a release for a robot at an event. Only
> the newest development build can be downloaded, so update the vendordep (**Check for updates (online)**) when a newer one is out. See
> [development builds](../reference/versions.md#development-builds).

Its calibrator, coprocessor program and examples are attached to the
[Development build](https://github.com/levyishai/GTSAMLocalizer/releases/tag/dev) pre-release.

Then:

1. Build the project once with an internet connection, so Gradle downloads the library.
2. Run the robot simulation and read `runner.getStatus().faultCode()` after `start`: `NATIVE_LIBRARY_UNAVAILABLE` means the native
   library did not load (the runner reports it instead of throwing).
3. Log `GTSAMLocalizerVersion.VERSION`, so every log says which version ran.

## Versions and updates

Versions follow the FRC season, as in `2027.0.2` for WPILib 2027 (see [version numbers](../reference/versions.md#version-numbers)).

WPILib's **Check for updates (online)** looks at the address in the vendordep's `jsonUrl`:

- a full release is offered the newest full release of its season;
- a pre-release is offered the newest version of its season of any kind, so a team on a beta gets the next beta, and then the full
  release;
- a development build is offered the newest development build, and never a release.

No vendordep is ever offered another season's version, which needs that season's WPILib. See
[Versions and releases](../reference/versions.md) for the details and the changes in each release.

## A version you built yourself

To use a library you built from source (see the repository's README), run `scripts/PublishLocal.ps1` on Windows. It builds the Windows
and SystemCore libraries and publishes them to your local Maven repository (`~/.m2`). Copy `java/build/vendordep/GTSAMLocalizer.json` into
the robot project's `vendordeps` folder, and add `mavenLocal()` to the repositories in its `build.gradle`.
