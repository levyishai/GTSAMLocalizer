# Cameras

The localizer works from each camera frame's raw tag corners, projected through the camera's lens model from the robot's pose at the
frame's capture time. Four things about a camera matter: its calibration, its pose on the robot, its clock, and how far it sees tags.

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
calibration cannot be used.

`pixelStandardDeviation` (1 px by default) is how much a detected corner wanders. It weighs the cameras against the odometry: lower
it for a sharp, well-calibrated camera, raise it for a blurry or poorly calibrated one.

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

## Time

Each frame carries its capture time, on the robot clock. PhotonVision's `result.getTimestampSeconds()` is the capture time in FPGA time
once PhotonVision's time sync with the robot is running, which it does by default. The localizer places the frame at that time, plus the
camera's `timeOffsetSeconds`.

A camera whose frames are consistently a few milliseconds late or early (a clock that drifts, an exposure the timestamp does not
account for) puts its tags where the robot was a moment ago, which shows when the robot turns. `gtsamcalibrator` measures each camera's
time offset; set it in `timeOffsetSeconds`.

Timestamps can also scatter from frame to frame: the driver's clock, the exposure, a rolling shutter's readout. A timing error moves
every corner of a frame by the corner's image velocity times the error, so on a turn it looks like the robot stepping sideways: turning
at 2 rad/s, a 5 ms error is 0.01 rad, 6 cm at 6 m. With the gyro holding the heading, the pose would move by that much.
`captureTimeStandardDeviationSeconds` tells the localizer how far the timestamps scatter. It then takes each frame's timing error as
noise its corners share: the frame counts less only along the direction a timing error moves its corners, and the frame gate allows
for it.

Leave it at zero when the timestamps are exact, as in a simulation that renders each frame at its own timestamp: a timing noise that
is not there costs the frames information on every fast turn. In the C++ simulator, with cameras whose timestamps scatter by 8 ms, on
a robot turning back and forth 5 to 7 m from the only tags it sees, setting it to 8 ms brought the RMS error from 1.3 to 0.6 cm and the
largest change of the error within one cycle from 1.7 to 0.4 cm, and kept the 27% of the frames the gate otherwise rejected
(`ScenarioTest.timingNoiseOfFarTagFramesIsTakenWhenItIsModeled`). Re-solving a log's batch files with another value (see
[Logging and replay](logging-and-replay.md)) shows what it does on the same inputs.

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

/** The unit ray from the camera through a corner. */
static double[] getRay(double[] cornersPixels, int corner, double[] cameraMatrix) {
    double x = (cornersPixels[corner * 2] - cameraMatrix[2]) / cameraMatrix[0];
    double y = (cornersPixels[corner * 2 + 1] - cameraMatrix[5]) / cameraMatrix[4];
    double length = Math.sqrt(x * x + y * y + 1);
    return new double[]{x / length, y / length, 1 / length};
}
```

The angle, unlike the tag's size in pixels, does not grow toward the edge of the image: a wide camera's pixels would show a tag at its
image edge at about 0.7 of its distance. When robot code leaves out a far tag, it should also leave out that frame's camera pose solve,
if it passes pose candidates: the localizer checks a candidate against its frame's tags.

> [!TIP]
> A frame report says why each frame was accepted or rejected, and the estimation report gives each tag's pixel error by distance.
> Look at them before choosing a cutoff.

## Pose candidates

A camera's own pose solve, such as PhotonVision's multi-tag result, can be passed as a `PoseCandidate`. Candidates never correct the
pose; they are used only for [recovery](health-and-fallback.md#recovery), when the localizer is lost or at startup without a reset.

```java
result.getMultiTagResult().ifPresent(multiTag -> {
    Pose3d fieldToCamera = new Pose3d().plus(multiTag.estimatedPose.best);
    Pose3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
    batch.addPoseCandidate(new PoseCandidate(cameraID, result.getTimestampSeconds(), fieldToRobot, 0, multiTag.fiducialIDsUsed.size()));
});
```

A single tag's solve can be a candidate too, with its ambiguity and a tag count of 1; it is trusted only when its ambiguity is low and its
heading agrees with the gyro.
