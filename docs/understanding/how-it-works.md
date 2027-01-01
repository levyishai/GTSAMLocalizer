# How the localizer works

This page follows one robot loop through the localizer, from the batch robot code submits to the pose it reads back. The defaults named
here are the config's; the [configuration reference](../using/configuration.md) lists them all.

```mermaid
flowchart TB
    A[Batch: odometry, frames, resets, candidates] --> B[Check inputs]
    B --> C[Odometry joins the 50 Hz poses]
    C --> D[Each frame meets the pose at its capture time]
    D --> E{Gate}
    E -- accepted --> F[Corners become factors]
    E -- rejected --> G[Frame report says why]
    F --> H[Smoother update]
    H --> I[Pose, covariance, health]
    A --> J[Candidates: recovery only]
    J --> K{Lost, contradicted or asked to?}
    K -- yes --> M{Candidates agree?}
    M -- yes --> L[Rebuild from the candidates, replay the last seconds]
    L --> H
```

## 1. Inputs are checked

Every input is checked before it reaches the solver: times must be finite and in order, poses must be real rotations, standard
deviations positive, corners finite and on any sensible image. A bad input is dropped and counted in the result's
`inputProblemCounts`, so it can never fault the solver. A gap in the odometry of up to 2 s is bridged by a step with a large
uncertainty; after a longer jump in its clock the localizer has no pose until the next reset or recovery.

## 2. Odometry joins the poses

The robot's pose is an unknown every 20 ms (a time grid at `poseKeyRateHertz`, 50 Hz), whatever rate the odometry arrives at. The
odometry steps between two grid poses are composed into one motion, with its uncertainty growing step by step, and that motion is the
factor between them. Height, roll and pitch get a tight factor that holds them near zero (1 mm and 0.06°), because a robot on the
floor does not move that way and the sensors see those directions poorly. On a field with ramps, the cameras can be
[tilted with the robot by its gyro](../using/odometry.md#ramps-and-bumps), while the pose itself stays on the floor.

The window keeps the last two seconds of grid poses (`smootherLagSeconds`). Older poses are folded into a single factor on what remains
(the oldest pose in the window, and any estimated quantity they saw).

## 3. A frame meets the pose at its capture time

A frame's capture time (plus the camera's time offset, when one is set or estimated) usually falls between two grid poses. The pose at
that moment is the earlier grid pose moved by the odometry up to the capture time (across the camera's time offset, by the robot's
velocity), so a frame is never applied at the wrong time, even when it arrives 100 ms late. A frame newer than the odometry so far waits
for it, up to 0.1 s. When a camera's timestamps scatter, [`captureTimeStandardDeviationSeconds`](../using/cameras.md#time) lets a frame
count less along the direction a timing error would move its corners.

## 4. The gate

Before a frame joins the graph, its corners are predicted from the current estimate and compared with the detected ones. The comparison
accounts for how sure the pose is right now: right after a reset, when the pose is uncertain, a frame that disagrees by many pixels can
still be right; when the pose is sure, the same disagreement is a blunder.

Even a good frame disagrees with the pose a little, because detected corners are never exact. The localizer works out how rare a
disagreement this large would be for a good frame. If fewer than one good frame in a thousand would disagree this much, the frame is
rejected, and its report says why. Each frame's report, accepted or rejected, is in the result.

This is what stops a flipped detection, a misread tag ID or a reflection from moving the pose.

<figure>
<video controls autoplay loop muted playsinline src="../../media/rejecting-bad-detections.mp4"></video>
<figcaption>Simulated: one frame in ten is a mirrored detection and one in three has a corner 40 px off. The gate rejects the frames that
disagree, the robust loss limits the rest, and the position error stays under a centimeter.</figcaption>
</figure>

## 5. Corners become factors

An accepted frame's corners become one factor (one per tag while tags are learned, unless the camera has
[timing noise](math.md#capture-time-noise) set), which says of each corner: "this point of this
tag, projected through this camera's lens from this pose, lands at this pixel, give or take the camera's [pixel noise](../using/cameras.md#pixel-noise)". The projection uses the camera's full calibration, so lens distortion is modeled, not ignored. A robust loss (Huber) limits
how hard any one corner can pull, so a corner that slips past the gate still cannot drag the pose.

## 6. The smoother update

The new factors go to the smoother (GTSAM's iSAM2, over the window), which updates only the part of the window they touch. The
result's pose is at the newest odometry time: the newest grid pose, moved by the odometry since. Its covariance is computed every 0.1 s
(`covarianceIntervalSeconds`), and the field-frame standard deviations in x, y and heading come from it.

## 7. Health

- **OK** while frames are being accepted.
- **DEGRADED** after 1.5 s without an accepted frame: the pose rides on odometry alone, and its uncertainty grows.
- **LOST** after 5 s without one, or before the localizer has a pose at all.

Robot code decides what to do with the health, such as holding a shot while it is not OK.
[`GTSAMFallbackPolicy`](../using/health-and-fallback.md#fallback) is a ready-made policy for robots that keep a second estimator.

## 8. Recovery

Pose candidates are camera pose solves robot code passes along, such as PhotonVision's multi-tag result. They never correct the estimate.
They are used only to recover, when the localizer is LOST, when the frames keep contradicting its pose, or when robot code asks for it:

- A candidate must be believable on its own: a multi-tag solve, or a single tag's with a low ambiguity whose heading agrees with the
  gyro; its tags must be close enough (8 m), and its own frame's corners must fit it.
- A single tag's candidate is turned around its tag to the gyro's heading. A camera measures the direction and distance of a tag well, and
  the way the tag faces poorly, and the pose solve takes the robot's place from both.
- Three candidates within one second, or two from different cameras, must agree with each other, to 15 cm and 2°, once the odometry has
  moved them to the same time.
- Before the localizer is LOST, the frames must have contradicted the pose for 0.2 s: none accepted, and at least five rejected by
  the gate or out of view from the pose. Only candidates newer than the last accepted frame count then, since the older ones fit the pose
  that has gone wrong. What usually made it wrong is wheels that turned without moving the robot, so the candidates may also differ by the
  distance the wheels report between them, and the newest count most.
- Then the estimate is rebuilt from their time, and the inputs since then, which the localizer keeps for five seconds, are replayed into
  it, so nothing since is lost.

The gyro's heading is kept through a recovery unless the candidates consistently disagree with it by more than 15° for half a second, as
after a wrong heading reset. A robot placed anywhere on the field finds itself this way, once its cameras have seen two tags within 8 m,
in one frame or one after the other. One tag's solves cannot start it, since there is no heading yet to reject a flipped one.

<figure>
<video controls autoplay loop muted playsinline src="../../media/recovering-from-a-collision.mp4"></video>
<figcaption>Simulated: a collision moves the robot 58 cm, which odometry cannot see. The frames now disagree with the pose, so the gate
rejects them; about half a second later, the candidates rebuild the estimate.</figcaption>
</figure>

## 9. What robot code reads

Each loop's result has the pose and its time, the covariance and the standard deviations, the health, a report for every frame,
recovery events with their evidence, and counts of dropped inputs. With an asynchronous runner the result is a loop or more old when
read, and `GTSAMSmartPoseProvider` moves it forward by the odometry since. When anything is being learned, the result also carries an
[estimation report](../using/learning.md#watching-it-learn) once a second.

The solver is deterministic, which is what lets AdvantageKit replay a match exactly; see
[logging and replay](../using/logging-and-replay.md).
