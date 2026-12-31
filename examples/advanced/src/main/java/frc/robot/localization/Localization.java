package frc.robot.localization;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMSmartPoseProvider;
import com.levyishai.gtsamlocalizer.OdometryStep;
import com.levyishai.gtsamlocalizer.PoseReset;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.runner.FaultCode;
import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import com.levyishai.gtsamlocalizer.runner.GTSAMCoprocessorRunner;
import com.levyishai.gtsamlocalizer.runner.GTSAMLocalizerRunner;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.Drivetrain;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.CompletableFuture;

/**
 * Runs GTSAMLocalizer. Once per robot loop, the odometry steps since the previous loop, every camera's new frames and any pose reset go into
 * one batch, which the localizer solves on a thread of its own. The newest result, brought forward to now, is the robot's pose.
 */
public class Localization {
    private final Drivetrain drivetrain;
    private final OdometryReader odometryReader;
    private final GTSAMLocalizerRunner runner = createRunner();
    private final GTSAMSmartPoseProvider poseProvider =
            new GTSAMSmartPoseProvider(LocalizationConstants.POSE_HISTORY_SECONDS, LocalizationConstants.ODOMETRY_SCALE);
    private final LocalizationDashboard dashboard = new LocalizationDashboard();
    private final double creationTimeSeconds = Timer.getFPGATimestamp();
    /** The running localizer's config, or null before the first start. */
    private GTSAMLocalizerConfig config = null;
    /** The running localizer's warnings, until they are reported. */
    private CompletableFuture<List<String>> runnerWarnings = null;
    private int restartCount = 0;
    private long cycleID = 0;
    private final List<OdometryStep> stepsForNextBatch = new ArrayList<>();
    private PoseReset resetForNextBatch = null;
    private boolean wasResetBeforeStart = false;
    /** The newest result of a localizer that works: a faulted one leaves it, so its pose can start the next localizer. */
    private GTSAMLocalizerResult latestResult = null;
    private FaultCode faultCode = FaultCode.NONE;
    private Optional<Pose2d> pose = Optional.empty();

    /**
     * @param drivetrain the drivetrain, whose telemetry callback this takes over to read the odometry at its full rate
     */
    public Localization(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        this.odometryReader = new OdometryReader(drivetrain);
        new LearnedValuesSaver(runner);
    }

    /**
     * Runs one loop: reads the newest result, and hands the localizer the loop's batch. Call it once per robot loop.
     */
    public void update() {
        odometryReader.updateClockDifference();
        takeOdometrySteps();
        if (hasStarted())
            readStatus(runner.getStatus());
        startWhenNeeded();

        // The batch is made every loop, also before the localizer starts, so the cameras' old frames do not pile up.
        final GTSAMCycleBatch batch = createBatch();
        if (hasStarted())
            runner.submit(batch);
        cycleID++;
        dashboard.publish(pose, getHealth(), faultCode);
    }

    /**
     * Sets the robot's pose, such as at the start of autonomous. The localizer's history before it is discarded. The drivetrain's own pose is
     * set separately, with {@link Drivetrain#resetPose}.
     *
     * @param robotPose the robot's pose now
     */
    public void resetPose(Pose2d robotPose) {
        if (!hasStarted()) {
            // Until the localizer starts, the drivetrain's own odometry carries the reset forward (see createKnownPoseReset).
            wasResetBeforeStart = true;
            return;
        }
        takeOdometrySteps();
        setReset(createReset(robotPose, poseProvider.getNewestOdometryTimeSeconds().orElse(Timer.getFPGATimestamp())));
        // Code that resets and then reads the pose in the same loop, as a path follower does, gets the new one.
        pose = Optional.of(robotPose);
    }

    /**
     * @return the robot's pose, brought forward to the newest odometry, or nothing before the localizer has one. While no camera sees a tag, it
     * follows the wheels and the gyro, so check {@link #getHealth} before relying on it for an accurate shot.
     */
    public Optional<Pose2d> getPose() {
        return pose;
    }

    /**
     * @return the newest result's health, or LOST before there is a result and after a fault
     */
    public Health getHealth() {
        return latestResult == null || faultCode != FaultCode.NONE ? Health.LOST : latestResult.health();
    }

    private static GTSAMLocalizerRunner createRunner() {
        return LocalizationConstants.SHOULD_USE_COPROCESSOR ? new GTSAMCoprocessorRunner(NetworkTableInstance.getDefault()) : new GTSAMAsyncRunner();
    }

    private boolean hasStarted() {
        return config != null;
    }

    private void takeOdometrySteps() {
        for (OdometryStep step : odometryReader.takeSteps()) {
            stepsForNextBatch.add(step);
            poseProvider.addOdometry(step);
        }
    }

    private void readStatus(RunnerStatus status) {
        faultCode = status.faultCode();
        if (faultCode == FaultCode.NONE)
            latestResult = status.latestResult();
        pose = poseProvider.getNewestPose(latestResult).map(Pose3d::toPose2d);
        reportRunnerWarnings();
        if (LocalizationConstants.SHOULD_LEARN_FIELD && latestResult != null)
            dashboard.publishLearnedTags(latestResult);
    }

    /**
     * Reports the running localizer's warnings about its config once: the runner has them after the localizer started, and nothing waits for
     * them on the robot loop.
     */
    private void reportRunnerWarnings() {
        if (runnerWarnings == null || !runnerWarnings.isDone())
            return;
        if (!runnerWarnings.isCompletedExceptionally())
            runnerWarnings.join().forEach(warning -> DriverStation.reportWarning("GTSAMLocalizer: " + warning, false));
        runnerWarnings = null;
    }

    private void startWhenNeeded() {
        if (shouldStartWithReadyCameras()) {
            config = LocalizerConfigFactory.createConfig(drivetrain.getModuleLocations());
            reportMissingCameras();
            start();
        } else if (shouldRestartAfterFault()) {
            restartCount++;
            start();
        }
    }

    /**
     * The localizer starts once every camera has reported its calibration, or after the timeout with the cameras that have. A camera that
     * reports later starts it again, with that camera too: PhotonVision often connects long after robot code starts, and the cameras are part
     * of the config a localizer is created from. What it learned since the start is then learned again.
     */
    private boolean shouldStartWithReadyCameras() {
        final long readyCameraCount = Arrays.stream(LocalizationConstants.CAMERAS).filter(LocalizationCamera::hasCalibration).count();
        final int startedCameraCount = hasStarted() ? config.cameras.size() : 0;
        final boolean hasTimedOut = Timer.getFPGATimestamp() - creationTimeSeconds > LocalizationConstants.CAMERA_CALIBRATION_TIMEOUT_SECONDS;
        return readyCameraCount > startedCameraCount && (readyCameraCount == LocalizationConstants.CAMERAS.length || hasTimedOut);
    }

    private void reportMissingCameras() {
        if (config.cameras.size() < LocalizationConstants.CAMERAS.length)
            DriverStation.reportWarning("GTSAMLocalizer starts with the cameras " + config.cameras.keySet() + " of " + LocalizationConstants.CAMERAS.length +
                    "; the others have not reported a calibration", false);
    }

    /**
     * @return whether the localizer faulted in a way that starting it again can fix, which a missing native library and a wrong config are not
     */
    private boolean shouldRestartAfterFault() {
        return (faultCode == FaultCode.NATIVE_CALL_FAILED || faultCode == FaultCode.UNEXPECTED_EXCEPTION) &&
                restartCount < LocalizationConstants.MAXIMUM_RESTARTS;
    }

    /**
     * Starts a localizer from the config, at the pose the robot is known to be at.
     */
    private void start() {
        runner.start(config, "");
        runnerWarnings = runner.getWarnings();
        faultCode = FaultCode.NONE;
        if (resetForNextBatch == null)
            createKnownPoseReset().ifPresent(this::setReset);
    }

    /**
     * @return a reset to the pose of the localizer before, or to the drivetrain's own, which has followed the robot since a reset made before
     * the first start; or nothing, and the localizer finds the robot from the cameras' pose solves
     */
    private Optional<PoseReset> createKnownPoseReset() {
        if (pose.isPresent())
            return Optional.of(createReset(pose.get(), poseProvider.getNewestOdometryTimeSeconds().orElse(Timer.getFPGATimestamp())));
        if (!wasResetBeforeStart)
            return Optional.empty();
        final SwerveDriveState state = drivetrain.getState();
        return Optional.of(createReset(state.Pose, odometryReader.toFPGATimeSeconds(state.Timestamp)));
    }

    private static PoseReset createReset(Pose2d robotPose, double timeSeconds) {
        return new PoseReset(timeSeconds, new Pose3d(robotPose), LocalizationConstants.RESET_STANDARD_DEVIATIONS);
    }

    private void setReset(PoseReset reset) {
        resetForNextBatch = reset;
        poseProvider.addReset(cycleID, reset);
    }

    private GTSAMCycleBatch createBatch() {
        final GTSAMCycleBatch batch = new GTSAMCycleBatch(cycleID, Timer.getFPGATimestamp());
        stepsForNextBatch.forEach(batch::addOdometry);
        stepsForNextBatch.clear();
        if (resetForNextBatch != null)
            batch.addReset(resetForNextBatch);
        resetForNextBatch = null;
        for (LocalizationCamera camera : LocalizationConstants.CAMERAS)
            camera.addFrames(batch);
        return batch;
    }
}
