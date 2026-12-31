# Solving on a coprocessor

The localizer can solve on a coprocessor instead of the robot controller: robot code sends each loop's batch over NetworkTables, and a
small program on the coprocessor sends the result back. The robot's CPU then does none of the solving. How much that saves is not
measured yet: there are no timings on a robot controller or on a coprocessor (see [performance](../results/performance.md)).

The program runs on ARM64 Linux with glibc 2.36 and the libstdc++ of GCC 12, or newer, as Debian 12 and Ubuntu 24.04 have. WPILib's
NetworkTables libraries also need `libatomic`, which a minimal Debian does not have: `sudo apt-get install libatomic1` installs it. CI
builds the program, checks these requirements, starts it on ARM64 Ubuntu 24.04 and in a Debian 12 container, and runs the library's tests
on the first. It has not been run on a coprocessor board yet. Nothing stops it from running beside PhotonVision on the same board, but the
two then share its processor, and that has not been tried either.

What changes, and what does not:

- **Robot code** creates a `GTSAMCoprocessorRunner` instead of a `GTSAMAsyncRunner`. It has the same interface, so everything else (the
  batches, the status, the [fallback](health-and-fallback.md), [logging and replay](logging-and-replay.md)) stays as it is.
- **Every input still passes through robot code,** so its log holds them all, and both replay modes work unchanged. A batch file is
  written on the robot.
- **A result arrives about one loop later,** plus the network's time. `GTSAMSmartPoseProvider` brings it forward to now with the
  odometry, as it does for `GTSAMAsyncRunner`. The solve times in the status are round trips: from submitting a batch to reading its
  result.
- **The coprocessor needs no clock sync:** every time in a batch is the robot's.

## Set up the coprocessor

1. Connect the coprocessor to the robot's network, with a static address on the team's subnet that nothing else uses (such as
   `10.TE.AM.12`).
2. Download `gtsamlocalizer-coprocessor-<version>-linuxarm64.tar.gz` from the
   [releases page](https://github.com/levyishai/GTSAMLocalizer/releases). Use the same version as the robot's vendordep: with another,
   the runner reports `NATIVE_LIBRARY_UNAVAILABLE` and no localizer starts.
3. Unpack it and install it as a service for your team number:

   ```
   tar -xzf gtsamlocalizer-coprocessor-<version>-linuxarm64.tar.gz
   cd gtsamlocalizer-coprocessor-<version>
   sudo ./install.sh <team number>
   ```

   If the program cannot start on that system, the installer says what is missing and installs nothing.

   The service starts with the coprocessor, connects to the robot by its team number as WPILib does, and restarts after a failure. Its
   log: `journalctl -u gtsamlocalizer-coprocessor -f`, which says when it connects and when robot code starts a localizer.

To update, or to change the team number, run `install.sh` again from the new version's folder: it replaces the program and restarts the
service. To remove it:

```
sudo systemctl disable --now gtsamlocalizer-coprocessor
sudo rm -r /opt/gtsamlocalizer-coprocessor /etc/gtsamlocalizer-coprocessor.conf /etc/systemd/system/gtsamlocalizer-coprocessor.service
sudo systemctl daemon-reload
```

The service runs the program with `--team` and `--name`; `--server` and `--port` are for a [simulated robot](#simulate-with-it):

| Option | Meaning |
| --- | --- |
| `--team <number>` | Connects to the robot of this team number, as WPILib does. |
| `--server <address>` | Connects to the NetworkTables server at this address instead, such as `127.0.0.1`. |
| `--port <port>` | The server's NetworkTables port, with `--server`. The default is NetworkTables' own, 5810. |
| `--name <name>` | The localizer's name, as robot code gives it to the runner. The default is `localizer`. |
| `--version` | Prints the program's version, which must be the library's in robot code. |

## Use it from robot code

```java
GTSAMLocalizerRunner runner = new GTSAMCoprocessorRunner(NetworkTableInstance.getDefault());
```

The rest is as with any runner: `start` with the config and the map, `submit` one batch per loop, and read `getStatus` every loop. The
[advanced example](../getting-started/examples.md#advanced) switches to it with `SHOULD_USE_COPROCESSOR` in `LocalizationConstants`.
The [AdvantageKit example](../getting-started/examples.md#advantagekit) has it as an IO of its own, `LocalizerIOCoprocessor`, which
`RobotContainer` creates instead of `LocalizerIOReal` with `SHOULD_USE_COPROCESSOR` in `LocalizerConstants`.

These things differ from the other runners:

- **The exports, the estimation report and the warnings are answered in `getStatus`.** Their futures complete during a later call to
  it, so read a future once it is done and never wait for one on the robot loop. A request made before the program has started the
  localizer waits for that; an answer that does not come within two seconds after it is the empty one.
- **The runner flushes NetworkTables after what it sends,** so a batch leaves in the loop it was submitted in instead of at
  NetworkTables' next periodic send.
- **[Batch files](logging-and-replay.md#batch-files) are written on the robot loop,** in `submit`, so slow storage can hold the loop up.

The batches and results are NetworkTables values, so a log of all of NetworkTables, which WPILib's `DataLogManager` makes unless
`DataLogManager.logNetworkTables(false)` is called, holds them too: some kilobytes per loop. The batches there lack
[what the swerve modules read](odometry.md#the-raw-readings), which the localizer does not use and the runner does not send; a batch
file holds it.

A robot with more than one localizer gives each a name, the same in robot code and on the coprocessor:
`new GTSAMCoprocessorRunner(instance, "front", stallLimitSeconds, backlogLimit, System::nanoTime)` and
`sudo ./install.sh <team number> front`. The service is for one name; a second localizer needs a second program, started by hand or by
a service of your own.

## When something goes wrong

The status says so, and [`GTSAMFallbackPolicy`](health-and-fallback.md) acts on it as with the other runners:

| What happens | The status | What the policy does |
| --- | --- | --- |
| The coprocessor is off, unplugged, or not yet booted | A stall, once a batch waits for its result longer than the stall limit (0.5 s by default) | Uses the other pose source |
| Results fall behind | An overload, once more batches wait than the backlog limit (25 by default); batches submitted from then on go without their tag frames and pose candidates | Uses the other pose source until the program has caught up |
| The connection was down and is back, and batches were lost | A stall while it is down, and then a fault, `NATIVE_CALL_FAILED` | Asks for a restart: robot code starts the localizer again with a reset from the other pose source |
| The program restarted, which lost the localizer's history | A fault, `NATIVE_CALL_FAILED` | The same restart |
| Another robot program uses the same localizer name, so the program dropped this one's localizer | A fault, `NATIVE_CALL_FAILED` | The same restart |
| The program started so long after robot code that the localizer's first batches were dropped | A stall until then, and then a fault, `NATIVE_CALL_FAILED` | The same restart |
| The program is another library version | A fault, `NATIVE_LIBRARY_UNAVAILABLE`, whose message names both versions | Uses the other pose source for good; install the same version |
| The config cannot create a localizer | A fault, `CREATE_FAILED`, with the reason | Uses the other pose source for good |

**A connection that was down.** NetworkTables ends a connection that has been silent for a second, tries again about once a second, and
then sends only the newest batch. The localizer would go on without the odometry in between, or without a reset that was given then. The
program answers every batch, in order, so the runner sees the loss at the first result that skips some, and reports the fault. A
connection that only stood still for a shorter time loses nothing: every batch arrives late, and nothing is restarted.

**Without the policy,** robot code has to answer `NATIVE_CALL_FAILED` in the same way: call `start` again, and put a reset into the next
batch. Until then the runner drops every batch, and the newest result stays the one it had when the fault came.

**The number of restarts.** Each lost connection uses one of the policy's restarts, two by default, and after them the localizer stays
unused. A robot whose coprocessor is often unplugged while it runs can have more, with
`new GTSAMFallbackPolicy(cyclesToSwitchBack, maximumRestarts)`.

**A coprocessor that boots after the robot.** Batches robot code submits before the program has started its localizer wait on the robot, up
to 500 of them (ten seconds of a 50 Hz loop), and are sent once it has, up to 50 each time the status is read. A coprocessor that boots a
little after the robot therefore still gets the first batches, with their reset. When more than 500 would have to wait, the first ones
could not all be kept, so none is sent: the status stays stalled, and once the program is there, the fault in the table asks for a
restart. A restart before the localizer's first result, as this one is after a slow boot, does not count as one of the policy's
restarts; a second one would.

## Simulate with it

The program also runs on a computer, against robot simulation. Build it from the library's source, with WPILib's NetworkTables libraries
for the computer:

```
python scripts/fetch-wpilib-native.py windowsx86-64 build/wpilib
cmake --preset msvc -DGTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY=build/wpilib
cmake --build --preset msvc-release --target gtsamlocalizer-coprocessor
```

Then run `gtsamlocalizer-coprocessor --server 127.0.0.1` while the simulation runs. The library's own tests do this on Windows, and
check that the program's results and exports are `GTSAMInlineRunner`'s, byte for byte. The program is
`build/msvc/coprocessor/RelWithDebInfo/gtsamlocalizer-coprocessor.exe`. On Linux, fetch `linuxx86-64`, configure with
`cmake --preset linux` and the same option, and build with `cmake --build build/linux --target gtsamlocalizer-coprocessor`; that build is not
part of CI.
