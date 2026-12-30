# Versions and releases

## Version numbers

Versions follow the FRC season, like WPILib's vendor libraries: `<year>.<minor>.<patch>`, where the year is the WPILib season the
release is built for, as in `2027.0.2`. A version works with its own season's WPILib only: 2026 versions run on the RoboRIO, 2027 ones on
SystemCore.

| Kind | Form | Example |
| --- | --- | --- |
| Full release | `<year>.<minor>.<patch>` | `2026.1.0` |
| Pre-release | `-alpha-<n>`, `-beta-<n>` or `-rc-<n>` added | `2026.1.0-alpha-1`, `2027.0.0-beta-2` |
| [Development build](#development-builds) | `-dev-<commits>-g<commit>` added to the version in the repository | `2026.0.1-dev-0012-g1a2b3c4` |

Within a year, `minor` grows with new features and `patch` with fixes. A new season starts a new year, built for that season's WPILib.

Robot code written for a full release keeps compiling with the later full releases of its season, and their `gtsamcalibrator` reads its
batch files. The one exception is code that constructs the library's result records itself, as a test may: a record can gain a field.

## Update channels

Each release is on the library's site, at its own address, and in its season's channels:

| File | Holds | Checked by |
| --- | --- | --- |
| `GTSAMLocalizer.json` | The newest full release; until the first full release, the newest pre-release | the install address |
| `vendordeps/<year>/GTSAMLocalizer.json` | The season's newest full release | full releases of that season |
| `vendordeps/<year>/GTSAMLocalizer-prerelease.json` | The season's newest version of any kind | pre-releases of that season |
| `vendordeps/GTSAMLocalizer-<version>.json` | That version | |
| `vendordeps/GTSAMLocalizer-dev.json` | The newest [development build](#development-builds) | development builds |

All under `https://levyishai.github.io/GTSAMLocalizer/`. A vendordep's `jsonUrl` names its channel, so WPILib's **Check for updates
(online)** offers a team on a full release the next full release of its season, and a team on a beta the next beta and then the full
release. No vendordep is offered another season's version, and no release is offered a development build.

Once `GTSAMLocalizer.json` holds a full release, no pre-release replaces it, of a later season either.

## What a release holds

Each release is built and tested on every platform by CI, from a tag on the main branch:

- the Maven artifacts (the Java library and the native library for each platform), on the site's Maven repository;
- the vendordep, on the site and attached to the [GitHub release](https://github.com/levyishai/GTSAMLocalizer/releases);
- `gtsamcalibrator` for Windows, Linux and macOS, attached to the release;
- the [coprocessor program](../using/coprocessor.md) for Linux ARM64 (`gtsamlocalizer-coprocessor-<version>-linuxarm64.tar.gz`),
  attached to the release;
- the [example projects](../getting-started/examples.md), each a zip with the release's vendordep, attached to the release;
- `SHA256SUMS.txt`, and GitHub's build attestations for every file, which `gh attestation verify <file> -R levyishai/GTSAMLocalizer`
  checks;
- the release notes: the pull requests merged since the previous version, with their authors, and a link to the full changelog. The
  [releases page](https://github.com/levyishai/GTSAMLocalizer/releases) lists every release with its notes.

A published version never changes: CI refuses to publish a version twice, and release tags cannot be moved.

## Development builds

Each push to the main branch that passes CI is published as the development build, which replaces the one before it; of pushes that
follow each other within one CI run's time, the ones in between may be skipped. It holds what a release holds, built the same way,
and differs in three things:

- **It is tested by CI only.** No release testing is done on it, and it may break or change with the next commit. For a robot at an
  event, use a release.
- **Its version names its commit**: the version in the repository's `version.txt` (the last release, or the next one once its number is
  raised), then `-dev-`, the number of commits since the newest release, and `-g` with the commit's short hash, as in
  `2026.0.1-dev-0012-g1a2b3c4`. It is never a release's version. `GTSAMLocalizerVersion.VERSION` and the native library report
  it, so a log says which commit ran.
- **Only the newest one is kept.** Its vendordep is always at `vendordeps/GTSAMLocalizer-dev.json`; its files are on the one GitHub
  pre-release [Latest Development Build](https://github.com/levyishai/GTSAMLocalizer/releases/tag/dev), under the tag `dev`, which moves with
  each build; and the build before it is removed from the site's Maven repository. A project whose vendordep names a removed build
  keeps building on a computer that already downloaded it, and fails to download it on any other: update the vendordep, which
  **Check for updates (online)** does.

The release's notes name the commit and list the pull requests merged since the newest release. The coprocessor program, the
calibrator and the examples attached to it are that build's; the coprocessor program must be the same build as the vendordep, as with
any version. To go back to releases, install a release's vendordep over the development build's.

## From 2026 to 2027

2027 versions are for WPILib 2027, with Java 25 and SystemCore, which WPILib renamed much of. The library's own classes and methods keep
their names, so most of what changes in robot code is WPILib's (its
[changelog](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html) lists its changes). What changes in the library:

- **The field's origin.** `GTSAMLocalizerConfig.createFromLayout` takes WPILib's `Field`, which replaces `AprilTagFieldLayout`, and whose
  default origin is the field's center, with x toward the blue alliance's wall. Every pose given to the localizer and every result is then
  in those coordinates; see [the field's coordinates](../using/configuration.md#the-fields-coordinates) for how to choose others.
- **`fieldCenter`**, a new setting, which `createFromLayout` sets. Code that fills `config.tags` itself must set it when the origin is not
  the field's center.
- **Maps** saved in 2026 are in the 2026 coordinates. Learn them again, or load them into a config with the same origin,
  `BLUE_ALLIANCE_WALL_RIGHT_SIDE`.
- **`exportLayoutJson`** writes WPILib 2027's layout format.
- **The clock.** Times are still seconds. WPILib 2027's own clock, NetworkTables' and Phoenix 6's are now the same one, so times from
  them need no conversion, but those that WPILib gives as whole numbers are nanoseconds, where they were microseconds.
- **Platforms.** SystemCore replaces the RoboRIO. On Linux, WPILib 2027's own libraries need glibc 2.38, so simulation needs Ubuntu 24.04
  or newer, and the coprocessor program Debian 13 or Ubuntu 24.04.
- **The batch files** of a 2026 version can still be read by the 2027 `gtsamcalibrator`.
