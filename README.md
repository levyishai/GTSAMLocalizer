# GTSAMLocalizer

A robot localizer for FRC, built on [GTSAM](https://gtsam.org). It takes the raw AprilTag corners your cameras detect, swerve odometry
and pose resets, and estimates where the robot is, with its uncertainty. It can also learn where a field's tags really are,
and calibrate the cameras and the wheels.

Robot code uses it through a WPILib vendordep: a Java API over a native library, for SystemCore and for simulation and replay on
Windows, Linux and macOS.
A separate program can do the solving on an ARM64 coprocessor instead of the robot controller.

**Documentation: [levyishai.github.io/GTSAMLocalizer](https://levyishai.github.io/GTSAMLocalizer/)**

![A simulated drive: the true pose in blue, GTSAMLocalizer's in green, WPILib's estimator's in red](docs/media/comparison.gif)

*In PhotonVision's simulation, on a field whose tags are off the official layout: GTSAMLocalizer (green) against WPILib's estimator fed
with PhotonVision's pose solves (red).*

![AdvantageScope replaying a simulated drive far from the tags: the true pose as a solid robot, GTSAMLocalizer's in green, WPILib's estimator's in red](docs/media/advantagescope-far-tags.gif)

*In AdvantageScope, on a field built to its layout, everything calibrated, with only two tags, 6 to 7 m away, and wheels that slip.
Over two whole 90 s runs with the library's defaults, GTSAMLocalizer (green) scored 2.1 and 1.9 cm RMS, and WPILib's estimator (red)
18.2 and 17.8 cm.
[More results](https://levyishai.github.io/GTSAMLocalizer/results/simulation/).*

> [!WARNING]
> **Status: alpha, not yet verified on a robot.** Everything is tested in simulation: a C++ simulator with injected errors, PhotonVision's
> simulation, and the SystemCore build on another ARM64 computer with the system SystemCore's is made from.
>
> **Disclaimer:** This code has huge chunks of code which are AI assisted/generated. While it has been somewhat reviewed, and heavily
> tested in simulations - *USE AT YOUR OWN RISK*. Unfortunately I lack the time and perhaps the skills to do this solely myself. This is
> simply a library I developed for myself and neighboring teams, and saw fit to publish :)

## Install

In VS Code, **WPILib: Manage Vendor Libraries**, then **Install new library (online)**, with the address of the newest version for WPILib 2027,
pre-releases included:

```
https://levyishai.github.io/GTSAMLocalizer/vendordeps/2027/GTSAMLocalizer-prerelease.json
```

To pin a version, use its own address, such as
`https://levyishai.github.io/GTSAMLocalizer/vendordeps/GTSAMLocalizer-2027.0.0-alpha-1.json`. The newest commit of `main` is at
`https://levyishai.github.io/GTSAMLocalizer/vendordeps/GTSAMLocalizer-dev.json`, as a development build that only CI has tested. See
[installation](https://levyishai.github.io/GTSAMLocalizer/getting-started/installation/).

## Learn more

- [Quick start](https://levyishai.github.io/GTSAMLocalizer/getting-started/quick-start/) and [examples](https://levyishai.github.io/GTSAMLocalizer/getting-started/examples/)
- [What is GTSAM?](https://levyishai.github.io/GTSAMLocalizer/understanding/what-is-gtsam/) and
  [how the localizer works](https://levyishai.github.io/GTSAMLocalizer/understanding/how-it-works/)
- [Calibrating a robot](https://levyishai.github.io/GTSAMLocalizer/calibration/calibrating-a-robot/) with `gtsamcalibrator`
- [Simulation results](https://levyishai.github.io/GTSAMLocalizer/results/simulation/)

## Repository layout

| Folder | Contents |
| --- | --- |
| `core/` | The C++17 solver, on GTSAM and Eigen only, with no WPILib. It also has the binary format (`WireFormat`) shared with Java and batch files. |
| `simulator/` | A synthetic robot, cameras and field with known errors, for the scenario tests. Its camera model is written separately from the core's, so a convention mistake in one cannot hide behind the same mistake in the other. |
| `jni/` | The JNI glue, with no logic: bytes in and out. |
| `coprocessor/` | The program that solves on a coprocessor for robot code, over NetworkTables, and its service installer. |
| `java/` | The Java API (`com.levyishai.gtsamlocalizer`), its tests, its protobuf messages and their generated classes, and the Gradle build that publishes the vendordep. |
| `tools/` | `gtsamcalibrator`, the offline calibration tool, and the program that runs the documentation's simulated scenarios. |
| `docs/` | The documentation site (MkDocs). |
| `examples/` | Example robot projects. |
| `scripts/` | Local publishing, a build's version, the release's vendordep channels and notes, the examples' vendordep versions, the checks of the Linux binaries, the download of WPILib's NetworkTables libraries for the coprocessor program, and the generation of the protobuf classes. |

## Building and testing

**Windows** needs Visual Studio Build Tools 2022, CMake 3.24 or newer and WPILib 2027 (its JDK 25). The first
configure downloads GTSAM and GoogleTest.

```
cmake --preset msvc
cmake --build --preset msvc-release
ctest --preset msvc-release
cd java
gradlew test
```

**Linux and macOS** need a C++17 compiler, CMake 3.24 or newer, Ninja and a JDK 25. On macOS the preset is `macos` and the folder
`build/macos`.

```
cmake --preset linux
cmake --build build/linux
build/linux/core/test/gtsamlocalizer_core_tests
build/linux/simulator/test/gtsamlocalizer_simulator_tests
cd java
./gradlew test -PnativeDirectory=../build/linux/jni -PtestOutputDirectory=../build/linux/test-output
```

The calibrator's tests are `build/linux/tools/test/gtsamlocalizer_tools_tests`. CI runs the suites that take
minutes each on Windows only (`DESKTOP_TOOLS_TEST_FILTER` in the workflow).

The Java tests run after the C++ ones, which write a simulator run that the Java tests replay through JNI. On Windows,
`scripts/PublishLocal.ps1` also cross-builds the SystemCore library (the `systemcore-windows` preset), with the SystemCore toolchain that
WPILib 2027 installs, and publishes both to the local Maven repository (`~/.m2`).
The `msvc-asan` preset runs everything under AddressSanitizer, and `msvc-checked` with assertions on and every Eigen value that was never
set starting as NaN. `-DGTSAMLOCALIZER_ENABLE_LTO=ON` adds link-time optimization to GCC and Clang release builds; the SystemCore and ARM64
presets turn it on.

The coprocessor program is built only when CMake is given WPILib's NetworkTables libraries, which a script fetches:
`python scripts/fetch-wpilib-native.py windowsx86-64 build/wpilib`, then `-DGTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY=build/wpilib` on the
configure. With it, `gradlew test -PcoprocessorProgram=<the program's path>` also runs the coprocessor runner against the program.

The documentation site builds with `pip install -r docs/requirements.txt` and `mkdocs serve`.

### The protobuf classes

`RunnerStatus` and `GTSAMLocalizerResult` are WPILib protobuf types. Their messages are defined in
`java/src/main/proto/gtsamlocalizer.proto`, and the [QuickBuffers](https://github.com/HebiRobotics/QuickBuffers) classes generated from
it are committed under `java/src/generated`, as WPILib commits its own, so building the library needs no protobuf tools. After changing
the `.proto` file, on Windows, Linux or macOS:

```
python scripts/generate-protobuf.py
```

and commit what it writes. The script downloads pinned versions of `protoc` and the QuickBuffers plugin once, into `build/protobuf-tools`
(`--tools-directory` for another folder), checks them against pinned checksums, and takes WPILib's own `.proto` files, for the geometry
types, from WPILib's wpimath jar. CI runs it with `--check`, which fails when the committed classes are not what the `.proto` file
generates. In the `.proto` file, never change or reuse a field's number, so that logs of every version stay readable. The native library
does not use protobuf: it keeps the library's own binary format.

The simulator injects known errors (wrong tag positions, a wrong mount, a time offset, a wheel radius error, flipped detections, wrong
resets, kidnapped starts), and the tests check that the localizer recovers each one, against limits set from requirements.

## Releasing

Raise the version in `version.txt` (`<year>.<minor>.<patch>`, with `-alpha-<n>`, `-beta-<n>` or `-rc-<n>` for a pre-release; a new
season starts a new year, with that year's WPILib in `java/build.gradle`), merge to `main`, or to the branch named after the version's year
while the next season is prepared there, and push the tag `v<version>` on that commit.
Keep a pre-release's number under 10: WPILib's check for updates compares it as text, so it does not offer `alpha-10` after `alpha-9`.

```
git tag v2027.0.1
git push origin v2027.0.1
```

CI builds and tests every platform, publishes the Maven repository and the vendordeps to the `gh-pages` branch, and makes a GitHub
release, marked as a pre-release for `-alpha`, `-beta` and `-rc`, with the vendordep, the calibrator for Windows, Linux and macOS, the
coprocessor program, the example projects, the licenses, their SHA-256 sums and build attestations. Its notes list the pull requests
merged since the previous version, with their authors. A published version never changes: a tag whose version is already published fails,
and release tags cannot be moved or deleted. A tag on a commit that is on neither `main` nor the year's branch fails too, and one on
the year's branch leaves the published documentation as it is.

After the release, raise `version.txt` to the next version (`2027.0.1` after `2027.0.0`) in the next pull request, with the examples' vendordeps
on the release (`scripts/update-example-vendordeps.py`). The development builds count their commits from the newest release, so only
under a new version do they come after those before it, for WPILib's check for updates.

Every push to `main` publishes the documentation and the development build: the same files, built as version
`<version.txt>-dev-<commits since the newest release>-g<commit>`, on one GitHub pre-release named "Latest Development Build", never
marked as the latest release, under the tag `dev`, which moves to the commit, with notes that name the commit and list the pull
requests merged since the newest release. Its vendordep is at `vendordeps/GTSAMLocalizer-dev.json` on the site, and its Maven
artifacts replace those of the development build before it; releases are not touched. A run on `main` is not cancelled by a newer
push, which waits for it.

Every pull request runs all of it as a dry run, of a release and of the development build, and publishes nothing: the site it would
publish is the `site-preview` artifact, the development release's files and notes the `dev-release-preview` artifact, and the run's
summary page lists them.

Before a tag, rehearse the release: `gh workflow run build-and-test.yml --ref <branch>` runs every build and test with the release's own
version, and keeps the release's files and notes as the `release-preview` artifact.

## License

GTSAMLocalizer is under the Mozilla Public License 2.0. This notice covers every file in this repository, except the example projects in
`examples/` and the files that carry another project's notice:

> This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy of the MPL was not distributed with this
> file, You can obtain one at <https://mozilla.org/MPL/2.0/>.

The full text is in [LICENSE](LICENSE). Robot code that uses the library keeps its own license; whoever distributes a changed version of
the library's files shares those files' source under the same license. The example projects are under the BSD 3-Clause License, so their
code can be copied into any robot project. The [licenses page](https://levyishai.github.io/GTSAMLocalizer/reference/licenses/) explains both.

The notices of everything the native library has compiled in are in [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md), which ships in the
jar and in every native zip.
