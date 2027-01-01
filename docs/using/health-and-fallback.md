# Health, uncertainty and fallback

Every result says how sure the localizer is, and the library has ready-made helpers to read the pose at the right time and, for teams that
want one, to fall back to another estimator.

## Health

| Health | When | What to do |
| --- | --- | --- |
| `OK` | Frames are being accepted. | Use the pose. |
| `DEGRADED` | No frame accepted for 1.5 s: the pose rides on odometry, and its uncertainty grows. | Usually still fine for driving; look at the standard deviations before precise actions. |
| `LOST` | No frame accepted for 5 s, or no pose yet. | Do not rely on the pose for precise actions: it still follows odometry, with its error growing. The localizer recovers when cameras see tags again and robot code passes [pose candidates](cameras.md#pose-candidates) (see [recovery](#recovery)). |

The thresholds are `degradedAfterSeconds` and `lostAfterSeconds`. `result.secondsSinceLastAcceptedFrame()` gives the time directly. It also
starts again at a reset and at a recovery, and it is 0 while there is no pose.

With no camera connected, or none that sees a tag, the localizer goes on with odometry alone, as any pose estimator does.

## Uncertainty

Each result has the pose's covariance (6×6, in the order roll, pitch, yaw, x, y, z, in the robot's frame), and for convenience the
standard deviations in the field's x and y and in heading:

```java
double xStandardDeviationMeters = result.fieldXStandardDeviationMeters();
double yStandardDeviationMeters = result.fieldYStandardDeviationMeters();
double headingStandardDeviationRadians = result.headingStandardDeviationRadians();
```

If the noise settings are right, the true position is within one standard deviation about 68% of the time per axis, and within two
about 95%. Typical uses: weigh the pose in another estimator, or hold a shot until the pose is sure enough. The covariance is recalculated
every 0.1 s (`covarianceIntervalSeconds`); `result.covarianceAgeSeconds()` says how old it is.

<figure>
<video controls autoplay loop muted playsinline src="../../media/pose-uncertainty.mp4"></video>
<figcaption>Simulated: no camera sees a tag for 8 seconds. The pose rides on odometry and its 95% ellipse grows with the distance driven;
the first frame after it pulls the pose back in. In this run the true position stayed inside the ellipse throughout.</figcaption>
</figure>

## Fallback

Optional, and most robots probably do not need it: the localizer as the only pose estimator is the normal setup. Without tags it follows
odometry, and it [recovers](#recovery) from a wrong pose, so a second estimator helps only when the solver itself stops: a fault, or a
processor too busy to keep up. For a cautious team, or one that solves on a [coprocessor](coprocessor.md), whose connection can also
fail, the library can switch between two estimators. Until the library has been [verified on a robot](../results/real-robot.md), keeping
one is a sensible precaution.

Keep the other pose estimator running, such as WPILib's `SwerveDrivePoseEstimator` or the drivetrain's own, so falling back is instant.
`GTSAMFallbackPolicy` decides each loop which pose to use:

```java
GTSAMFallbackPolicy fallbackPolicy = new GTSAMFallbackPolicy();

// Every loop, before submitting the batch, so a restart's reset can go into it:
RunnerStatus status = runner.getStatus();
FallbackDecision decision = fallbackPolicy.update(isLocalizerEnabled, status);
if (decision.shouldRestart()) {
    runner.start(config, "");
    // then submit a reset from the other estimator's pose
}
Pose2d pose = decision.isUsingLocalizer() ? localizerPose : otherEstimatorPose;
```

The localizer is usable while it is enabled, has no fault, stall or overload, has a pose, and is not LOST. Switching back to it needs it
usable for 25 loops in a row (half a second at 50 Hz), so the choice does not flap. `decision.reason()` says why, as a `FallbackReason`:

| Reason | Meaning |
| --- | --- |
| `USING_LOCALIZER` | Usable, for long enough. |
| `DISABLED` | Robot code passed `false`, for example from a dashboard switch. |
| `FAULT` | The localizer or its native library faulted. |
| `STALLED` | A batch has waited longer than the runner's stall limit (0.2 s for `GTSAMAsyncRunner`). |
| `OVERLOADED` | The runner's queue is full (50 batches for `GTSAMAsyncRunner`), and whole batches are being dropped. A reset in a batch dropped for a full queue is kept for the next batch the runner takes. |
| `NO_POSE` | No result yet, or one without a pose. |
| `LOST` | The newest result's health is LOST. |
| `SWITCHING_BACK` | Usable, but not yet for long enough. |

After a fault, the policy asks for a restart, at most twice over its life. One restart before the localizer's first result, as when a
coprocessor boots long after the robot, does not count.
`new GTSAMFallbackPolicy(cyclesToSwitchBack, maximumRestarts)` changes the 25 and the 2. A fault a restart cannot fix, such as a native
library that cannot load, is not restarted. The poses are not blended, so the pose can jump at a switch; log `decision.hasChanged()`
to see when. The runner's own limits are in the [configuration reference](configuration.md#runner-limits).

## The pose now

With `GTSAMAsyncRunner` or `GTSAMCoprocessorRunner`, the newest result is a loop or more old by the time it is read, and the robot has
kept moving. `GTSAMSmartPoseProvider` moves it forward by the odometry since its time:

```java
GTSAMSmartPoseProvider poseProvider = new GTSAMSmartPoseProvider(1.0);   // seconds of odometry history to keep

// Every loop, with the same steps and resets that go into the batch:
steps.forEach(poseProvider::addOdometry);
if (poseReset != null)
    poseProvider.addReset(loopCount, poseReset);

Optional<Pose3d> poseNow = poseProvider.getNewestPose(status.latestResult());
Optional<Pose3d> poseAtCapture = poseProvider.getPoseAt(status.latestResult(), captureTimeSeconds);
```

`getNewestPose` gives the pose at the newest odometry; `getPoseAt` at any recent time, such as when a game piece camera captured a frame.
After a reset, until a result that includes it arrives, poses start from the reset, so give the provider the reset in the loop that makes
it. The provider uses only the values it is given, so it
works the same with every runner and in an AdvantageKit replay. Call it from the robot loop's thread. If the config has an
[`odometryScale`](odometry.md#the-wheel-scale), give it to the provider too: `new GTSAMSmartPoseProvider(1.0, config.odometryScale)`.

## Resets

A `PoseReset` is a pose robot code knows, with its standard deviations: the autonomous starting pose, or a driver's reset against a wall.
The history before it is discarded, so the localizer cannot be pulled back to the old pose. Give honest standard deviations: a starting
pose measured by placing the robot by eye is good to a few centimeters, not millimeters, and a reset that claims more than it knows
holds the localizer to a wrong pose until frames overrule it.

Two things a reset is not for:

- **"I do not know where the robot is".** A reset with huge standard deviations still says where the robot probably is, and from a pose far
  off, the frames may never be accepted. Submit no reset instead, and let the localizer find itself from
  [pose candidates](cameras.md#pose-candidates).
- **Repeating a pose the localizer already has.** Every reset counts as a new measurement. Resetting to the localizer's own pose, or to
  another estimator's, many times a second while the [tags are being learned](learning.md) slowly moves the whole learned map.

## Recovery

When the localizer is LOST, or when a batch calls `requestReinit()` (from a button, say), it rebuilds the estimate from pose candidates
that agree ([how](../understanding/how-it-works.md#8-recovery); [passing candidates](cameras.md#pose-candidates)). The same path gives
a first pose to a localizer started without a reset. Each recovery is in the result's `reinitEvents`, with the candidates that agreed.

**Without pose candidates there is no recovery:** a localizer with a wrong pose, or one started without a reset, then stays LOST until robot
code submits a reset.

A push or a wrong reset can leave a pose that is wrong and still confident: every frame then contradicts it, and is rejected. The localizer
does not wait until it is LOST there. After half a second of it (`contradictionSeconds`) and at least five such frames, it recovers as soon
as candidates captured since then agree. That is usually within a second, also after a reset to the other alliance's side of the field; a
heading far off can take about two, since the candidates have to disagree with the gyro for a while first. Robot code sees the pose jump
back, and the event in `reinitEvents`.

One tag in sight is enough for it. A tag that was moved by more than the [frame gate](../understanding/how-it-works.md) allows therefore
takes the pose with it while the cameras see no other. On a field whose tags are not where the layout says,
[learn them](learning.md) first.
