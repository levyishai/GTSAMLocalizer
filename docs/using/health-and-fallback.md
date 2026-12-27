# Health, uncertainty and fallback

A localizer that is right most of the time is not enough for a match: robot code also needs to know when it is not. Every result says how
sure the localizer is, and the library has ready-made helpers to fall back to another estimator and to read the pose at the right time.

## Health

| Health | When | What to do |
| --- | --- | --- |
| `OK` | Frames are being accepted. | Use the pose. |
| `DEGRADED` | No frame accepted for 1.5 s: the pose rides on odometry, and its uncertainty grows. | Usually still fine for driving; look at the standard deviations before precise actions. |
| `LOST` | No frame accepted for 5 s, or no pose yet. | Use another pose source. The localizer recovers by itself when cameras see tags again (see [recovery](#recovery)). |

The thresholds are `degradedAfterSeconds` and `lostAfterSeconds`. `result.secondsSinceLastAcceptedFrame()` gives the time directly.

## Uncertainty

Each result has the pose's covariance (6×6, in the order roll, pitch, yaw, x, y, z, in the robot's frame), and for convenience the
standard deviations in the field's x and y and in heading:

```java
double xStandardDeviationMeters = result.fieldXStandardDeviationMeters();
double yStandardDeviationMeters = result.fieldYStandardDeviationMeters();
double headingStandardDeviationRadians = result.headingStandardDeviationRadians();
```

If the noise settings are right, the true position is within one standard deviation about 68% of the time, and within two about 95%.
Typical uses: weigh the pose in another estimator, or hold a shot until the pose is sure enough. The covariance is recalculated every
0.1 s (`covarianceIntervalSeconds`); `result.covarianceAgeSeconds()` says how old it is.

<figure>
<video autoplay loop muted playsinline src="../../media/pose-uncertainty.mp4"></video>
<figcaption>Simulated: no camera sees a tag for 8 seconds. The pose rides on odometry and its 95% ellipse grows with the distance driven;
the first frame after it pulls the pose back in. In this run the true position stayed inside the ellipse throughout.</figcaption>
</figure>

## Fallback

Keep another pose estimator running, such as WPILib's `SwerveDrivePoseEstimator` or the drivetrain's own, so falling back is instant.
`GTSAMFallbackPolicy` decides each loop which pose to use:

```java
GTSAMFallbackPolicy fallbackPolicy = new GTSAMFallbackPolicy();

// Every loop, before submitting the batch, so a restart's reset can go into it:
RunnerStatus status = runner.getStatus();
FallbackDecision decision = fallbackPolicy.update(isLocalizerEnabled, status);
if (decision.shouldRestart()) {
    runner.start(config, mapText);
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
| `STALL` | A batch has waited longer than the runner's stall limit. |
| `OVERLOADED` | The runner's queue is full, and whole batches are being dropped. |
| `NO_POSE` | No result yet, or one without a pose. |
| `LOST` | The newest result's health is LOST. |
| `SWITCHING_BACK` | Usable, but not yet for long enough. |

After a fault, the policy asks for a restart, at most twice over its life (the constructor takes both numbers). A fault a restart cannot
fix, such as a native library that cannot load, is not restarted. The poses are not blended, so the pose can jump at a switch; log
`decision.hasChanged()` to see when.

## The pose now

With `GTSAMAsyncRunner` or `GTSAMCoprocessorRunner`, the newest result is a loop or more old by the time it is read, and the robot has
kept moving.
`GTSAMSmartPoseProvider` moves it forward by the odometry since its time:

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
After a reset, until a result that includes it arrives, poses start from the reset. The provider uses only the values it is given, so it
works the same with every runner and in an AdvantageKit replay. Call it from the robot loop's thread.

## Resets

A `PoseReset` is a pose robot code knows, with its standard deviations: the autonomous starting pose, or a driver's reset against a wall.
The history before it is discarded, so the localizer cannot be pulled back to the old pose. Give honest standard deviations: a starting
pose measured by placing the robot by eye is good to a few centimeters, not millimeters, and a reset that claims more than it knows
holds the localizer to a wrong pose until frames overrule it.

## Recovery

When the localizer is LOST, it recovers from **pose candidates**: camera pose solves robot code passes along, such as PhotonVision's
multi-tag results (see [cameras](cameras.md#pose-candidates)). Three candidates within a second, or two from different cameras, that
agree to 10 cm and 2° rebuild the estimate from their time, and the last five seconds of inputs are replayed into it. A single-tag
candidate counts only with a low ambiguity and a heading that agrees with the gyro, which rejects the flipped one of a tag's two
solutions.

This also gives a first pose to a localizer that starts without a reset: a robot placed anywhere on the field finds itself once a camera
sees two or more tags within 5 m (a single tag's solve cannot start it). To recover on demand, for example from a button, call `batch.requestReinit()`. Each recovery is in the result's `reinitEvents`, with
the candidates that agreed.
