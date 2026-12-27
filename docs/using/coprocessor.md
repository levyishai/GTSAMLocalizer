# Solving on a coprocessor

The localizer can solve on a coprocessor instead of the robot controller: robot code sends each loop's batch over NetworkTables, and a
small program on the coprocessor sends the result back. The robot's CPU then does none of the solving, which matters most on a RoboRIO
and while learning the field or the cameras, when a solve takes longest. The program runs on Linux ARM64; it is built and tested for a
Rubik Pi 3 (Ubuntu 24.04), and runs on any ARM64 Linux with glibc 2.34 or newer.

What changes, and what does not:

- **Robot code** creates a `GTSAMCoprocessorRunner` instead of a `GTSAMAsyncRunner`. It has the same interface, so everything else (the
  batches, the status, the [fallback](health-and-fallback.md), [logging and replay](logging-and-replay.md)) stays as it is.
- **Every input still passes through robot code,** so its log holds them all, and both replay modes work unchanged. A batch file is
  written on the robot.
- **A result arrives about one loop later,** plus the network's time. `GTSAMSmartPoseProvider` brings it forward to now with the
  odometry, as it does for the threaded runner.
- **The coprocessor needs no clock sync:** every time in a batch is the robot's.

## Set up the coprocessor

1. Install Ubuntu 24.04 on the Rubik Pi 3 and connect it to the robot's network, with a static address on the team's subnet (such as
   `10.TE.AM.11`).
2. Download `gtsamlocalizer-coprocessor-<version>-linuxarm64.tar.gz` from the
   [releases page](https://github.com/levyishai/GTSAMLocalizer/releases): the same version as the robot's vendordep, which the program
   checks.
3. Unpack it and install it as a service for your team number:

   ```
   mkdir gtsamlocalizer-coprocessor && tar -xzf gtsamlocalizer-coprocessor-<version>-linuxarm64.tar.gz -C gtsamlocalizer-coprocessor
   cd gtsamlocalizer-coprocessor
   sudo ./install.sh <team number>
   ```

   The service starts with the coprocessor, connects to the robot by its team number as WPILib does, and restarts after a failure. Its
   log: `journalctl -u gtsamlocalizer-coprocessor -f`, which says when it connects and when robot code starts a localizer.

To update, install the new version the same way. To remove it: `sudo systemctl disable --now gtsamlocalizer-coprocessor`.

## Use it from robot code

```java
GTSAMLocalizerRunner runner = new GTSAMCoprocessorRunner(NetworkTableInstance.getDefault());
```

The rest is as with any runner: `start` with the config and the map, `submit` one batch per loop, and read `getStatus` every loop. The
[advanced example](../getting-started/examples.md) switches to it with `SHOULD_USE_COPROCESSOR` in `LocalizationConstants`.

A robot with more than one localizer gives each a name, the same in robot code and on the coprocessor:
`new GTSAMCoprocessorRunner(instance, "front", stallLimitSeconds, backlogLimit, System::nanoTime)` and
`sudo ./install.sh <team number> front`.

## When something goes wrong

The status says so, and [`GTSAMFallbackPolicy`](health-and-fallback.md) acts on it as with the other runners:

| What happens | The status | What the policy does |
| --- | --- | --- |
| The coprocessor is off, unplugged, or not yet booted | A stall, once a batch waits for its result longer than the stall limit (0.5 s by default) | Uses the other pose source until results come again |
| Results fall behind | An overload, once more batches wait than the backlog limit (25 by default) | Uses the other pose source |
| The coprocessor restarted, which lost the localizer's history | A fault, `NATIVE_CALL_FAILED` | Asks for a restart: robot code starts the localizer again with a reset from the other pose source |
| The coprocessor runs another library version | A fault, `NATIVE_LIBRARY_UNAVAILABLE` | Uses the other pose source for good; install the same version |
| The config cannot create a localizer | A fault, `CREATE_FAILED` | Uses the other pose source for good |

Batches robot code submits before the coprocessor has started its localizer wait on the robot (up to ten seconds of them) and are sent
once it has, so a coprocessor that boots after the robot still gets the start of autonomous.

## Simulate with it

The program also runs on a computer, against robot simulation. Build it from the library's source, with WPILib's NetworkTables libraries
for the computer (`python scripts/fetch-wpilib-native.py windowsx86-64 build/wpilib`, then CMake with
`-DGTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY=build/wpilib`), and run `gtsamlocalizer-coprocessor --server 127.0.0.1` while the simulation
runs. The library's own tests do exactly this, and check that its results are the threaded runner's, byte for byte.
