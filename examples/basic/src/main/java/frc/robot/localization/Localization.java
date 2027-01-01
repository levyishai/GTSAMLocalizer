package frc.robot.localization;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder;
import com.levyishai.gtsamlocalizer.OdometryStep;
import com.levyishai.gtsamlocalizer.PoseReset;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.runner.FaultCode;
import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import com.levyishai.gtsamlocalizer.runner.GTSAMLocalizerRunner;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.Drivetrain;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;

/**
 * Runs GTSAMLocalizer. The drivetrain's odometry thread turns each odometry sample into a step; once per robot loop, the steps since the
 * previous loop, every camera's new frames and any pose reset go into one batch, the localizer solves it on a thread of its own, and the
 * newest pose comes back.
 */
public class Localization {
    private static final double[] NO_ACCELERATIONS = new double[0];

    private final Drivetrain drivetrain;
    private final GTSAMLocalizerRunner runner = new GTSAMAsyncRunner();
    private final GTSAMOdometryStepBuilder odometryStepBuilder;
    /** The gyro's pitch and roll, which tilt the cameras with the robot. */
    private final StatusSignal<Angle> pitch, roll;
    /** The steps the odometry thread made since the main loop last took them. */
    private final Queue<OdometryStep> odometrySteps = new ConcurrentLinkedQueue<>();
    /** The steps taken from the odometry thread for the next batch. */
    private final List<OdometryStep> stepsForNextBatch = new ArrayList<>();
    private final Field2d field = new Field2d();
    private final double creationTimeSeconds = Timer.getFPGATimestamp();
    /**
     * The FPGA clock minus Phoenix's clock, which the drivetrain's timestamps use. It is read once per loop on the main thread, so a
     * thread switch between the two clock reads can never move one odometry sample's time alone.
     */
    private volatile double fpgaMinusPhoenixSeconds = Timer.getFPGATimestamp() - Utils.getCurrentTimeSeconds();
    private PoseReset resetForNextBatch = null;
    private long cycleID = 0;
    private double newestOdometryTimeSeconds = Double.NaN;
    /** How many cameras the running localizer has, or 0 before it starts. */
    private int startedCameraCount = 0;
    private boolean wasResetBeforeStart = false;
    private GTSAMLocalizerResult latestResult = null;
    private boolean hasFault = false;

    /**
     * @param drivetrain the drivetrain, whose telemetry callback this takes over to read the odometry at its full rate
     */
    public Localization(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        this.odometryStepBuilder = new GTSAMOdometryStepBuilder(drivetrain.getModuleLocations());
        // Copies of the Pigeon's signals, since they are refreshed on the odometry thread, and sent at the odometry rate.
        pitch = drivetrain.getPigeon2().getPitch().clone();
        roll = drivetrain.getPigeon2().getRoll().clone();
        BaseStatusSignal.setUpdateFrequencyForAll(drivetrain.getOdometryFrequency(), pitch, roll);
        drivetrain.registerTelemetry(this::addOdometrySample);
        SmartDashboard.putData("Localization/Field", field);
    }

    /**
     * Runs one loop: closes the loop's batch, hands it to the localizer, and reads the newest result. Call it once per robot loop.
     */
    public void update() {
        fpgaMinusPhoenixSeconds = Timer.getFPGATimestamp() - Utils.getCurrentTimeSeconds();
        takeOdometrySteps();
        if (shouldStartWithReadyCameras())
            start(createConfig());

        // The batch is made every loop, also before the localizer starts, so the cameras' old frames do not pile up.
        final GTSAMCycleBatch batch = createBatch();
        if (startedCameraCount == 0)
            return;
        runner.submit(batch);
        readStatus(runner.getStatus());
    }

    /**
     * Sets the localizer's pose, such as at the start of autonomous. Its history before it is discarded.
     *
     * @param robotPose the robot's pose now
     */
    public void resetPose(Pose2d robotPose) {
        if (startedCameraCount == 0) {
            // Before the localizer starts, the drivetrain's own odometry carries the reset forward (see setResetToKnownPose).
            wasResetBeforeStart = true;
            return;
        }
        takeOdometrySteps();
        setReset(robotPose, Double.isNaN(newestOdometryTimeSeconds) ? Timer.getFPGATimestamp() : newestOdometryTimeSeconds);
    }

    /**
     * @return the newest result's pose; nothing before there is one, or after a fault. With the asynchronous runner it is a loop or more old
     * when it is read, about 6 cm at 3 m/s; GTSAMSmartPoseProvider (see the advanced example) brings it forward to the newest odometry. While
     * no camera sees a tag, the pose follows the wheels and the gyro, so check {@link #getHealth} before relying on it for an accurate shot.
     */
    public Optional<Pose2d> getPose() {
        return latestResult != null && latestResult.hasPose() && !hasFault ? Optional.of(latestResult.fieldToRobot().toPose2d()) : Optional.empty();
    }

    /**
     * @return the newest result's health, or LOST before there is a result and after a fault
     */
    public Health getHealth() {
        return latestResult == null || hasFault ? Health.LOST : latestResult.health();
    }

    /**
     * Runs on the drivetrain's odometry thread, at the odometry rate. The drivetrain's timestamps are on Phoenix's clock, and the localizer
     * takes every time on the FPGA clock, which PhotonVision's capture times use.
     */
    private void addOdometrySample(SwerveDriveState state) {
        final double timestampSeconds = state.Timestamp + fpgaMinusPhoenixSeconds;
        BaseStatusSignal.refreshAll(pitch, roll);
        odometrySteps.addAll(odometryStepBuilder.addSamples(
                new SwerveModulePosition[][]{state.ModulePositions}, new Rotation2d[]{state.RawHeading}, new double[]{timestampSeconds},
                new double[]{pitch.getValueAsDouble()}, new double[]{roll.getValueAsDouble()}, NO_ACCELERATIONS
        ));
    }

    private GTSAMCycleBatch createBatch() {
        final GTSAMCycleBatch batch = new GTSAMCycleBatch(cycleID++, Timer.getFPGATimestamp());
        stepsForNextBatch.forEach(batch::addOdometry);
        stepsForNextBatch.clear();
        if (resetForNextBatch != null)
            batch.addReset(resetForNextBatch);
        resetForNextBatch = null;
        for (LocalizationCamera camera : LocalizationConstants.CAMERAS)
            camera.addFrames(batch);
        return batch;
    }

    /**
     * The localizer starts once every camera has reported its calibration, or after the timeout with the cameras that have. A camera that
     * reports later starts it again, with that camera too: PhotonVision often connects long after robot code starts, and the cameras are
     * part of the config a localizer is created from.
     */
    private boolean shouldStartWithReadyCameras() {
        final long readyCameraCount = Arrays.stream(LocalizationConstants.CAMERAS).filter(LocalizationCamera::hasCalibration).count();
        final boolean hasTimedOut = Timer.getFPGATimestamp() - creationTimeSeconds > LocalizationConstants.CAMERA_CALIBRATION_TIMEOUT_SECONDS;
        return readyCameraCount > startedCameraCount && (readyCameraCount == LocalizationConstants.CAMERAS.length || hasTimedOut);
    }

    private GTSAMLocalizerConfig createConfig() {
        final GTSAMLocalizerConfig config = GTSAMLocalizerConfig.createFromLayout(LocalizationConstants.FIELD_LAYOUT);
        config.odometryScale = LocalizationConstants.ODOMETRY_SCALE;
        // Not used by the localizer: a batch file carries them for gtsamcalibrator swerve.
        config.swerveModuleLocations = drivetrain.getModuleLocations();
        for (LocalizationCamera camera : LocalizationConstants.CAMERAS)
            camera.createConfig().ifPresent(cameraConfig -> config.cameras.put(camera.getCameraID(), cameraConfig));
        return config;
    }

    private void start(GTSAMLocalizerConfig config) {
        if (config.cameras.size() < LocalizationConstants.CAMERAS.length)
            DriverStation.reportWarning("GTSAMLocalizer starts with the cameras " + config.cameras.keySet() + " of " +
                    LocalizationConstants.CAMERAS.length + "; the others have not reported a calibration", false);
        runner.start(config, "");
        startedCameraCount = config.cameras.size();
        if (resetForNextBatch == null)
            setResetToKnownPose();
    }

    /**
     * Gives a localizer that just started the pose known so far: the one before it had, or the drivetrain's own, which has followed the
     * robot since a reset made before the first start.
     */
    private void setResetToKnownPose() {
        if (getPose().isPresent()) {
            setReset(getPose().get(), latestResult.poseTimeSeconds());
        } else if (wasResetBeforeStart) {
            final SwerveDriveState state = drivetrain.getState();
            setReset(state.Pose, state.Timestamp + fpgaMinusPhoenixSeconds);
        }
    }

    /**
     * Sets the next batch's reset: the robot's pose at a time, such as a robot code reset at the newest odometry sample, or the drivetrain's
     * own pose at the time of its state.
     */
    private void setReset(Pose2d robotPose, double timeSeconds) {
        resetForNextBatch = new PoseReset(timeSeconds, new Pose3d(robotPose), LocalizationConstants.RESET_STANDARD_DEVIATIONS);
    }

    /**
     * Takes the steps the odometry thread made since the last call, for the next batch.
     */
    private void takeOdometrySteps() {
        for (OdometryStep step = odometrySteps.poll(); step != null; step = odometrySteps.poll()) {
            stepsForNextBatch.add(step);
            newestOdometryTimeSeconds = step.endTimeSeconds();
        }
    }

    private void readStatus(RunnerStatus status) {
        latestResult = status.latestResult();
        hasFault = status.faultCode() != FaultCode.NONE;
        getPose().ifPresent(field::setRobotPose);
        SmartDashboard.putString("Localization/Health", getHealth().name());
        SmartDashboard.putString("Localization/Fault", status.faultCode().name());
    }
}
