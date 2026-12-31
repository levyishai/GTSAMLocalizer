# Cameras

The localizer works from each camera frame's raw tag corners, projected through the camera's lens model from the robot's pose at the
frame's capture time. What matters about a camera: its calibration, its pose on the robot, its clock, how far it sees tags, and its
own pose solves, which are used only to recover.

## Calibration

Calibrate each camera in PhotonVision at the resolution it runs at, with enough views to cover the whole image, edges included. The
localizer uses the full calibration (the camera matrix and 8 distortion coefficients), so a tag at the edge of a wide lens's image is
placed as accurately as one in the middle. A poor calibration shows up as residuals that grow toward the edges of the image.

PhotonLib reports the calibration once the camera is connected:

```java
Optional<Matrix<N3, N3>> cameraMatrix = photonCamera.getCameraMatrix();
Optional<Matrix<N8, N1>> distortion = photonCamera.getDistCoeffs();
if (cameraMatrix.isPresent() && distortion.isPresent())
    cameraConfig.setIntrinsics(cameraMatrix.get().getData(), distortion.get().getData());
```

Start the localizer once every camera has reported its calibration, or after a timeout with the cameras that have; a camera without a
calibration cannot be used. PhotonVision often connects long after robot code starts, and one camera after the other. The cameras are
part of the config a localizer is created from, so when a camera reports its calibration later, start the localizer again with a config
that has it too, and a reset to the pose the robot knows. Without that, all of the camera's frames are rejected for the rest of the run.
The [examples](../getting-started/examples.md) do this.

`pixelStandardDeviation` (1 px by default) is how much a detected corner wanders. It weighs the cameras against the odometry: lower
it for a sharp, well-calibrated camera, raise it for a blurry or poorly calibrated one.

## Limelight

The localizer takes frames from any vision software that gives each tag's four raw corners, the capture time and the calibration. For a
Limelight there are two ways:

- **PhotonVision on the Limelight.** PhotonVision has images for several Limelight models (see
  [its installation page](https://docs.photonvision.org/en/latest/docs/quick-start/quick-install.html)). It is then a camera like any
  other, and everything on this page applies.
- **Limelight's own software.** The [AdvantageKit example](../getting-started/examples.md#advantagekit) has an IO for it,
  `VisionIOLimelight`.

> [!WARNING]
> `VisionIOLimelight` has never run with a real Limelight. Limelight does not document the order of the corners, whether their pixels
> are raw, the format of its calibration file, or whether every frame is published; the IO takes them from results and calibration files
> that teams published. Its Javadoc lists each of these and how to check them. Do so before you trust the pose.

`VisionIOLimelight` gives a MegaTag 1 pose the largest ambiguity of the tags in its results, and counts a tag without one as fully
ambiguous. With a LimelightOS version whose results have no ambiguity, single-tag MegaTag 1 poses are therefore not used, neither by the
drive's own estimator nor to start or recover the localizer.

It needs three things set up:

1. The JSON results and the corners, turned on in the Output tab of every pipeline you use.
2. The camera's calibration file, made at the pipeline's resolution, in the robot project as
   `src/main/deploy/limelight/<name>.cal`.
3. The camera's pose on the robot in both places: the web interface, for the MegaTag poses, and `robotToCamera`, for the localizer.

## The mount

`robotToCamera` is the camera's pose relative to the robot's origin (the point the odometry tracks, normally the center of the robot on
the floor), in WPILib's convention: x forward, y left, z up, the camera looking along its own x axis. This is the same transform
PhotonLib's pose estimator takes.

A mount measured from CAD or with a tape is usually a centimeter and a degree or two off, and a degree of yaw is 10 cm at 6 m. The
localizer's gate rejects frames that disagree with the pose, so a badly wrong mount shows up as rejected frames from that camera; a
slightly wrong one as a pose that shifts when that camera sees a tag. Calibrate the mounts from a log with
[`gtsamcalibrator`](../calibration/calibrating-a-robot.md).

**A camera that moves** (on a turret or an elevator) gives each frame its own mount, for the frame's capture time:

```java
batch.addTagFrame(new TagFrame(cameraID, captureTimeSeconds, tags, robotToCameraAtCapture));
```

`null` uses the configured mount.

## A camera that was hit

A camera that is knocked during a match points somewhere else than `robotToCamera` says. `result.turnedCameras()` names the cameras that are
turned on their mounts now, with the angle:

```java
for (TurnedCamera camera : result.turnedCameras())
    DriverStation.reportWarning("Camera " + camera.cameraID() + " is turned by " + Math.toDegrees(camera.turnRadians()) + " degrees", false);
```

The localizer goes on using the camera as before: what to do is up to robot code. It can only warn, so the mount is looked at after the
match; or leave the camera's frames out of the batches; or start the localizer again with that camera's `mountMode` set to `ESTIMATED` and a
wide prior, which [learns the mount again](learning.md#learning-a-cameras-mount).

How it works: the gyro and the flat floor say how the robot is turned, whatever its position is. A camera whose tags suddenly say
something else was turned; a push moves the robot, but does not turn a camera against the gyro. Every camera is compared with what it
showed before, so a mount that was always a little off does not count.

It is made to miss a small turn rather than to raise a false alarm. In [simulation](../results/simulation.md#a-camera-that-was-hit) it
found nearly every turn of 5° or more, about two thirds of those of 3°, and hardly any under 2°. Know its limits before acting on it:

- **It does not see a camera that moved without turning.**
- **A robot that does not stand flat can look like a turned camera.** On a bump or on a game piece, every camera is tilted against the floor.
  With several cameras that see tags this is recognized most of the time, since all of them turn the same way; with one, it is not. The
  camera is no longer reported once the robot stands flat again, so robot code can wait for some seconds of it before it acts, or
  ignore it while the gyro's pitch or roll is not near zero.
- It needs tags in view for a second or more, and more than one tag to tell a turned camera from a tag that was moved.
- A camera that was already turned when the localizer started is reported only if it is off by much more than its `mountPriorStandardDeviations`.
- It has only been tested in simulation.

`config.isCameraCheckEnabled = false` turns it off.

## Time

Each frame carries its capture time, on the robot clock. PhotonVision's `result.getTimestampSeconds()` is that, in FPGA time, once its
time sync with the robot runs, which it does by default. Two settings correct a camera's timing:

| Setting | For | How to find it |
| --- | --- | --- |
| `timeOffsetSeconds` | Frames that are late or early by the same amount every time. The pose lags in turns while that camera sees tags. | [`gtsamcalibrator`](../calibration/calibrating-a-robot.md) measures it. |
| `captureTimeStandardDeviationSeconds` | Timestamps that scatter from frame to frame. Frames are rejected, or the pose steps sideways, on fast turns far from the tags. | In a replay that [solves again](logging-and-replay.md#two-ways-to-replay), try a few values, such as 0.004, 0.008 and 0.012, and keep the smallest past which the `REJECTED_CHI_SQUARE` frames and the pose's jumps on fast turns hardly fall any more. [This run](../results/simulation.md#when-timestamps-scatter) compares such values against the true pose. |

A timing error moves every corner of a frame by the corner's image velocity times the error. Turning at 2 rad/s, 5 ms is 0.01 rad,
which is 6 cm at 6 m; since the gyro holds the heading, the localizer reads it as that sideways step. With
`captureTimeStandardDeviationSeconds` set, a frame counts less only along the direction a timing error moves its corners, and the
frame gate allows for it ([the math](../understanding/math.md#capture-time-noise)).

Leave it at zero when the timestamps are exact: a timing noise that is not there costs the frames information on every fast turn.
PhotonVision's simulation is not such a case as it ships: it stamps a frame up to 20 ms after the pose it rendered (see [its
timestamps](../results/simulation.md#photonvisions-simulated-timestamps)). In the C++ simulator, modeling an 8 ms scatter cut the error
far from the tags from 1.3 to 0.5 cm and kept the 27% of the frames the gate otherwise rejected
([result](../results/simulation.md#timing)).

## Far tags

A corner's error is measured in pixels, so a far tag already counts less: one pixel spans more distance the farther the tag is. Far tags
are still the least accurate, and the ones most likely to be misread. Robot code can leave out tags beyond a distance before adding the
frame. A tag's distance can be estimated from its corners alone, with no robot pose, from the angle its widest edge spans:

```java
static double estimateTagDistanceMeters(double[] cornersPixels, double[] cameraMatrix, double tagSizeMeters) {
    double widestEdgeRadians = 0;
    for (int corner = 0; corner < 4; corner++) {
        double[] ray = getRay(cornersPixels, corner, cameraMatrix);
        double[] nextRay = getRay(cornersPixels, (corner + 1) % 4, cameraMatrix);
        double cosine = ray[0] * nextRay[0] + ray[1] * nextRay[1] + ray[2] * nextRay[2];
        widestEdgeRadians = Math.max(widestEdgeRadians, Math.acos(Math.max(-1, Math.min(1, cosine))));
    }
    return tagSizeMeters / (2 * Math.tan(widestEdgeRadians / 2));
}

/** The unit ray from the camera through a corner. The lens's distortion is ignored, which is enough for a cutoff. */
static double[] getRay(double[] cornersPixels, int corner, double[] cameraMatrix) {
    double x = (cornersPixels[corner * 2] - cameraMatrix[2]) / cameraMatrix[0];
    double y = (cornersPixels[corner * 2 + 1] - cameraMatrix[5]) / cameraMatrix[4];
    double length = Math.sqrt(x * x + y * y + 1);
    return new double[]{x / length, y / length, 1 / length};
}
```

A distance taken from the tag's size in pixels reads short toward the image's edge, about 0.7 of the true distance at the edge of a
wide lens; the angle does not. When robot code leaves out a far tag, it should also leave out that frame's camera pose solve, if it
passes pose candidates: the localizer checks a candidate against its frame's tags.

> [!TIP]
> A frame report says why each frame was accepted or rejected. Each tag's pixel error by distance is in the estimation report, which
> exists only while something is estimated (see [watching it learn](learning.md#watching-it-learn)). Look at them before choosing a
> cutoff.

## Pose candidates

A camera's own pose solve, such as PhotonVision's multi-tag result, can be passed as a `PoseCandidate`. Candidates never correct the
pose; they are used only for [recovery](../understanding/how-it-works.md#8-recovery), when the pose is wrong or lost or at startup without
a reset, and by [`gtsamcalibrator`](../calibration/calibrating-a-robot.md) to start from. Pass them: without them the localizer cannot
recover.

```java
result.getMultiTagResult().ifPresent(multiTag -> {
    Pose3d fieldToCamera = new Pose3d().plus(multiTag.estimatedPose.best);
    Pose3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
    batch.addPoseCandidate(new PoseCandidate(cameraID, result.getTimestampSeconds(), fieldToRobot, 0, multiTag.fiducialIDsUsed.size()));
});
```

A frame with one tag has no multi-tag result. Its solve can be a candidate too, with its ambiguity and a tag count of 1:

```java
if (result.getMultiTagResult().isEmpty()) {
    for (PhotonTrackedTarget target : result.getTargets()) {
        Optional<Pose3d> fieldToTag = fieldLayout.getTagPose(target.getFiducialId());
        // PhotonVision gives an ambiguity below zero when it has no solve.
        if (fieldToTag.isEmpty() || target.getPoseAmbiguity() < 0)
            continue;
        Pose3d fieldToRobot = fieldToTag.get().plus(target.getBestCameraToTarget().inverse()).plus(robotToCamera.inverse());
        batch.addPoseCandidate(new PoseCandidate(cameraID, result.getTimestampSeconds(), fieldToRobot, target.getPoseAmbiguity(), 1));
    }
}
```

What the localizer asks of them, with the [defaults](configuration.md#recovery):

- **To start without a reset, it needs multi-tag candidates.** A single tag's is trusted only when its ambiguity is under 0.2 and its
  heading is within 10° of the gyro's, and before the first pose there is no heading to compare with.
- Three candidates within one second must agree to 10 cm and 2°, or two from different cameras.
- Each one's camera must be within 5 m of the tags it saw, on average, and the frame's corners must fit the candidate. Pass a candidate in
  the same batch as its frame, so this can be checked.
