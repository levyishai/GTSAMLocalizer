# Quick start

This page is the smallest correct use of the library, in four steps. The [basic example](examples.md#basic) is the same code in a
complete robot project on CTRE's generated swerve.

Every robot loop, robot code puts everything that happened since the previous loop into a **batch**: the odometry, the camera frames,
and any pose reset. The localizer solves it, and robot code reads back the newest result. All times are seconds on the robot clock, the
FPGA timestamp, which PhotonVision's capture times already use.

## 1. Configure

```java
GTSAMLocalizerConfig config = GTSAMLocalizerConfig.createFromLayout(AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField));

CameraConfig frontCamera = new CameraConfig();
frontCamera.robotToCamera = ROBOT_TO_FRONT_CAMERA;    // the camera's pose on the robot, in WPILib's conventions
config.cameras.put(FRONT_CAMERA_ID, frontCamera);
```

The config holds the field's tags, each camera, and the solver's settings; the defaults suit a typical robot, and
[configuration](../using/configuration.md) lists the few things to set. Each camera also needs its lens calibration, which PhotonVision reports once it is
connected:

```java
Optional<Matrix<N3, N3>> cameraMatrix = photonCamera.getCameraMatrix();
Optional<Matrix<N8, N1>> distortion = photonCamera.getDistCoeffs();
if (cameraMatrix.isPresent() && distortion.isPresent())
    frontCamera.setIntrinsics(cameraMatrix.get().getData(), distortion.get().getData());
```

Start the localizer once every camera has reported its calibration.

## 2. Start a runner

```java
GTSAMLocalizerRunner runner = new GTSAMAsyncRunner();
runner.start(config, "");                    // "": no map text of an earlier run, which only a localizer that goes on learning needs
```

The three runners have the same interface and differ in where the solving happens:

| Runner | Where it solves | Choose it when |
| --- | --- | --- |
| `GTSAMAsyncRunner` | On a thread of its own, on the robot controller | The default on a robot: a slow solve delays the result, never the robot loop. |
| `GTSAMInlineRunner` | On the calling thread, inside `submit` | Replays and tests: each batch's result is in the status as soon as `submit` returns, so results do not depend on timing. On a robot, only if the slowest loop fits in the loop's time: a recovery replays up to five seconds of inputs in one loop. Do not [learn](../using/learning.md) with it on a robot: a learning update is slower, and needs more stack than the robot loop's thread may have. |
| `GTSAMCoprocessorRunner` | On an ARM64 [coprocessor](../using/coprocessor.md), over NetworkTables | The robot controller has no processor time to spare. As with `GTSAMAsyncRunner`, a result is a loop or more old when it is read, and the network adds its own time. A lost connection stops the results and shows as a stall, so here a [fallback](../using/health-and-fallback.md#fallback) is worth having. Not yet run on a coprocessor board. |

None of them throws: a missing native library or an internal fault shows in `runner.getStatus()`.

## 3. Every loop, submit a batch

```java
GTSAMCycleBatch batch = new GTSAMCycleBatch(loopCount, Timer.getFPGATimestamp());
odometryStepsSinceLastLoop.forEach(batch::addOdometry);
addCameraFrames(batch);
if (startingPose != null)                    // in the loop that sets the pose, such as at the start of autonomous
    batch.addReset(new PoseReset(Timer.getFPGATimestamp(), new Pose3d(startingPose),
            new PoseStandardDeviations(0.05, 0.05, 0.01, 0.01, 0.01, Math.toRadians(2))));
runner.submit(batch);
```

**Odometry.** An `OdometryStep` is how the robot moved, in its own frame, between two times, with six standard deviations. Each step
starts where the previous one ended. For swerve, [`GTSAMOdometryStepBuilder`](../using/odometry.md#the-step-builder) makes them from the
module positions and the gyro, ideally at the odometry thread's rate.

**Camera frames.** A `TagFrame` is one frame of one camera: its capture time and each tag's four corners, exactly as PhotonVision
detects them. The localizer uses the corners, not the camera's pose solve.

```java
void addCameraFrames(GTSAMCycleBatch batch) {
    for (PhotonPipelineResult result : photonCamera.getAllUnreadResults()) {
        List<TagObservation> tags = new ArrayList<>();
        for (PhotonTrackedTarget target : result.getTargets()) {
            if (target.getFiducialId() < 0 || target.getDetectedCorners().size() != 4)
                continue;
            double[] corners = new double[8];
            for (int corner = 0; corner < 4; corner++) {
                corners[corner * 2] = target.getDetectedCorners().get(corner).x;
                corners[corner * 2 + 1] = target.getDetectedCorners().get(corner).y;
            }
            tags.add(new TagObservation(target.getFiducialId(), corners));
        }
        if (!tags.isEmpty())
            batch.addTagFrame(new TagFrame(FRONT_CAMERA_ID, result.getTimestampSeconds(), tags));
    }
}
```

**Pose candidates.** The cameras' own pose solves, which the localizer uses only to find itself when its pose is wrong or missing. The
code above does not pass them, so it cannot recover from a wrong pose: add them as [cameras](../using/cameras.md#pose-candidates) shows,
and as every example does.

**Pose resets.** A `PoseReset` is a pose robot code knows, such as the autonomous starting pose, with its time and its standard
deviations: x, y, z in meters, then roll, pitch and yaw in radians. All six must be above zero, or the reset is dropped. The localizer
needs one to start, unless it [finds itself](../using/health-and-fallback.md#recovery) from pose candidates. A reset stamped with the
current time is a little ahead of the newest odometry, and is applied once the odometry reaches it, a loop later.

## 4. Use the pose

```java
RunnerStatus status = runner.getStatus();
GTSAMLocalizerResult result = status.latestResult();
if (result != null && result.hasPose()) {
    Pose3d fieldToRobot = result.fieldToRobot();
    double xStandardDeviationMeters = result.fieldXStandardDeviationMeters();
}
```

The result also has the full covariance, the health (`OK`, `DEGRADED` when no frame was accepted for a while, or `LOST`), and a report
on every frame. Two helpers are on the [health, uncertainty and fallback](../using/health-and-fallback.md) page:

- `GTSAMSmartPoseProvider` gives the pose at the newest odometry, since an asynchronous result is a loop or more old when it is read. Most
  robots want it.
- `GTSAMFallbackPolicy` decides each loop whether to drive on the localizer or on another pose estimator the robot keeps running. It is
  optional, and most robots probably do not need a second estimator.

## Next

- Calibrate the cameras' mounts and the wheels from a log with [`gtsamcalibrator`](../calibration/calibrating-a-robot.md): mounts measured
  by hand are usually off by a centimeter or a degree, which costs accuracy at a distance.
- Log the localizer's inputs with AdvantageKit, so any match can be replayed: [logging and replay](../using/logging-and-replay.md).
- Learn a field's real tag poses at an event: [learning the field](../using/learning.md).
