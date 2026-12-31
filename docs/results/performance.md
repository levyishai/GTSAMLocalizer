# Performance and benchmarks

The localizer's cost is its time per robot loop: the time it takes to process one loop's batch. With `GTSAMAsyncRunner` the solve runs
on a thread of its own, so a slow loop delays the result, not the robot loop (see the
[runners](../getting-started/quick-start.md#2-start-a-runner)).

## On a computer

Measured with [`gtsamcalibrator benchmark`](../calibration/gtsamcalibrator.md#benchmark) on one core of an Intel Core Ultra 7 155H laptop
(Windows 11, release build), with release 2026.0.0. Each log is two minutes of the C++
simulator's default scenario (the 2026 field, four cameras, the robot driving and turning all over it), 6,000 loops at 50 Hz. Each
number is the median of five runs:

| Setting | Frames with tags | Mean | 99th percentile | Max | Peak memory |
| --- | --- | --- | --- | --- | --- |
| Tags fixed (a match) | 75 a second | **0.11 ms** | 0.36 ms | 3.0 ms | 41 MB |
| Tags fixed, cameras at twice the frame rate | 150 a second | **0.11 ms** | 0.29 ms | 0.7 ms | 50 MB |
| One camera's mount and time offset estimated | 75 a second | **0.09 ms** | 0.50 ms | 1.1 ms | 41 MB |
| The whole field learned (`createLearnFull()`, 32 tags) | 75 a second | **0.77 ms** | 5.1 ms | 8.0 ms | 88 MB |

A laptop's speed changes with its temperature and power settings: the same build measured again gave a match's 99th percentile
anywhere from 0.28 to 0.36 ms.

Peak memory is the whole calibrator process's, of which the loaded log is most in every row but the last. A robot controller
is slower than a laptop; by how much has not been measured (see [below](#on-a-robot-controller)).

## What drives the cost

- **Frames.** Each accepted frame adds its corners to the graph; twice the frames cost little more here: a mean of
  0.108 ms against 0.105 ms.
- **Estimated quantities.** A fixed map leaves the graph a chain of the last two seconds of poses, which each update touches only at its
  end. An estimated tag or camera is tied to every pose that saw it, so an update reaches much further back. The smoother is then
  updated at most every `estimationUpdateIntervalSeconds` (0.1 s) instead of every loop, which is why one estimated camera's mean is
  below a match's while its 99th percentile is above it. Learning the whole field costs the most time and memory, which is why it is
  meant for practice and calibration, not matches: use the learned layout with the tags fixed for a match (see
  [learning](../using/learning.md#using-the-learned-field)). While learning, each update keeps the part of the factorization that
  holds the tags and folds only its new rows into it; with GTSAM's own elimination, which factors all of it again, the same log
  took about three times as long, in the mean, the 99th percentile and the maximum, measured in turns.
- **The covariance**, computed every 0.1 s (`covarianceIntervalSeconds`): the costliest of the slow loops while learning.
- **The smoother's own work:** a relinearization, now and then.
- **A recovery** rebuilds the estimate and replays the last five seconds of inputs, in one loop.

The benchmark's report lists the loops over twice the median by which of these happened in them, and the slowest loops.

## On a robot controller

| Controller | Time per loop |
| --- | --- |
| RoboRIO | Not yet available |
| SystemCore | Not supported yet: the vendordep has no native library for it |

Nor is there a timing of the [coprocessor program](../using/coprocessor.md) on a coprocessor, or of the round trip to one.

## Measuring it yourself

On your own logs: write a batch file from a replay (see [logging and replay](../using/logging-and-replay.md#batch-files)), and run

```
gtsamcalibrator benchmark robot.batches
```

`--priors <file>` runs the log again with a setting changed, such as a longer smoother lag or another gauge, and ends with a table
comparing them.

The logs above come from the library's own simulator, built with its tests (see the repository's README). On Windows:

```
gtsamlocalizer_docs_runs benchmark logs
gtsamcalibrator benchmark logs\match-30fps.batches
```

It writes `match-30fps`, `match-60fps`, `one-camera-mount-and-time-offset` and `learn-full`.
