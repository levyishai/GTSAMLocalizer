package frc.robot.localization;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder;
import com.levyishai.gtsamlocalizer.GTSAMSmartPoseProvider;
import com.levyishai.gtsamlocalizer.OdometryStep;
import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.PoseReset;
import com.levyishai.gtsamlocalizer.config.CameraConfig;
import com.levyishai.gtsamlocalizer.config.EstimationMode;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.config.TagEstimationConfig;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.result.TurnedCamera;
import com.levyishai.gtsamlocalizer.result.QuantityKind;
import com.levyishai.gtsamlocalizer.runner.FallbackDecision;
import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import com.levyishai.gtsamlocalizer.runner.GTSAMCoprocessorRunner;
import com.levyishai.gtsamlocalizer.runner.GTSAMFallbackPolicy;
import com.levyishai.gtsamlocalizer.runner.GTSAMLocalizerRunner;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Drivetrain;

import java.io.IOException;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.Queue;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ConcurrentLinkedQueue;

/**
 * Runs GTSAMLocalizer next to the drivetrain's own pose estimator, and decides each loop which pose the robot uses.
 * <p>
 * The drivetrain's odometry thread turns each odometry sample, with the gyro's pitch, roll and acceleration, into a step. Once per robot
 * loop, the steps since the previous loop, every camera's new frames and any pose reset go into one batch, which the localizer solves on a
 * thread of its own. The drivetrain's estimator keeps running too, fed with the cameras' pose solves, and {@link GTSAMFallbackPolicy}
 * switches to it whenever the localizer is not usable, so falling back is instant.
 */
public class Localization {
    private static final String USE_LOCALIZER_KEY = "Localization/Use Localizer";

    private final Drivetrain drivetrain;
    private final GTSAMLocalizerRunner runner = LocalizationConstants.SHOULD_USE_COPROCESSOR ?
            new GTSAMCoprocessorRunner(NetworkTableInstance.getDefault()) : new GTSAMAsyncRunner();
    private final GTSAMFallbackPolicy fallbackPolicy = new GTSAMFallbackPolicy();
    private final GTSAMSmartPoseProvider poseProvider = new GTSAMSmartPoseProvider(LocalizationConstants.POSE_HISTORY_SECONDS);
    private final GTSAMOdometryStepBuilder odometryStepBuilder;
    private final StatusSignal<Angle> pitch, roll;
    private final StatusSignal<LinearAcceleration> accelerationX, accelerationY;
    /** The steps the odometry thread made since the main loop last took them. */
    private final Queue<OdometryStep> odometrySteps = new ConcurrentLinkedQueue<>();
    /** The steps taken from the odometry thread for the next batch. */
    private final List<OdometryStep> stepsForNextBatch = new ArrayList<>();
    private final Field2d field = new Field2d();
    private final StructPublisher<Pose2d> robotPosePublisher = createPosePublisher("RobotPose");
    private final StructPublisher<Pose2d> localizerPosePublisher = createPosePublisher("LocalizerPose");
    private final StructPublisher<Pose2d> drivetrainPosePublisher = createPosePublisher("DrivetrainPose");
    private final StructArrayPublisher<Pose3d> learnedTagPosesPublisher = NetworkTableInstance.getDefault()
            .getStructArrayTopic("Localization/LearnedTagPoses", Pose3d.struct).publish();
    private final double creationTimeSeconds = Timer.getFPGATimestamp();
    /**
     * The FPGA clock minus Phoenix's clock, which the drivetrain's timestamps use. It is read once per loop on the main thread, so a
     * thread switch between the two clock reads can never move one odometry sample's time alone.
     */
    private volatile double fpgaMinusPhoenixSeconds = Timer.getFPGATimestamp() - Utils.getCurrentTimeSeconds();
    private GTSAMLocalizerConfig config = null;
    private String mapText = "";
    private PoseReset resetForNextBatch = null;
    private long cycleID = 0;
    private boolean wasResetBeforeStart = false;
    private GTSAMLocalizerResult latestResult = null;
    private Optional<Pose2d> localizerPose = Optional.empty();
    private boolean isUsingLocalizer = false;
    /** The running localizer's warnings, until they are reported. */
    private CompletableFuture<List<String>> runnerWarnings = null;
    private final Alert turnedCameraAlert = new Alert("", Alert.AlertType.kWarning);

    /**
     * @param drivetrain the drivetrain, whose telemetry callback this takes over to read the odometry at its full rate
     */
    public Localization(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        this.odometryStepBuilder = new GTSAMOdometryStepBuilder(drivetrain.getModuleLocations(), LocalizationConstants.ODOMETRY_STEP_CONFIG);
        // Copies of the Pigeon's signals, since they are refreshed on the odometry thread, and sent at the odometry rate, so a short
        // collision is not missed between updates.
        this.pitch = drivetrain.getPigeon2().getPitch().clone();
        this.roll = drivetrain.getPigeon2().getRoll().clone();
        this.accelerationX = drivetrain.getPigeon2().getAccelerationX().clone();
        this.accelerationY = drivetrain.getPigeon2().getAccelerationY().clone();
        BaseStatusSignal.setUpdateFrequencyForAll(drivetrain.getOdometryFrequency(), pitch, roll, accelerationX, accelerationY);
        drivetrain.registerTelemetry(this::addOdometrySample);
        SmartDashboard.putData("Localization/Field", field);
        // The dashboard switch that turns the localizer's pose off, for the drivetrain's own estimator alone.
        SmartDashboard.putBoolean(USE_LOCALIZER_KEY, true);
        SmartDashboard.putData("Localization/Save Map", Commands.runOnce(this::saveMap).ignoringDisable(true));
        SmartDashboard.putData("Localization/Save Calibration", Commands.runOnce(this::saveCalibration).ignoringDisable(true));
    }

    /**
     * Runs one loop: closes the loop's batch, decides which pose the robot uses, and hands the batch to the localizer. Call it once per
     * robot loop.
     */
    public void update() {
        fpgaMinusPhoenixSeconds = Timer.getFPGATimestamp() - Utils.getCurrentTimeSeconds();
        takeOdometrySteps();
        if (config == null || config.cameras.size() < LocalizationConstants.CAMERAS.length)
            startWithReadyCameras();

        final GTSAMCycleBatch batch = new GTSAMCycleBatch(cycleID, Timer.getFPGATimestamp());
        stepsForNextBatch.forEach(batch::addOdometry);
        stepsForNextBatch.clear();
        if (resetForNextBatch != null)
            batch.addReset(resetForNextBatch);
        resetForNextBatch = null;
        // The cameras' frames are read every loop, also before the localizer starts, so old frames do not pile up.
        for (LocalizationCamera camera : LocalizationConstants.CAMERAS)
            for (PoseCandidate poseSolve : camera.addFrames(batch))
                addToDrivetrainEstimator(poseSolve);

        if (config != null) {
            final RunnerStatus status = runner.getStatus();
            reportRunnerWarnings();
            final FallbackDecision decision = fallbackPolicy.update(SmartDashboard.getBoolean(USE_LOCALIZER_KEY, true), status);
            if (decision.shouldRestart()) {
                startRunner();
                final PoseReset reset = createResetFromDrivetrain();
                batch.addReset(reset);
                poseProvider.addReset(cycleID, reset);
            }
            runner.submit(batch);
            latestResult = status.latestResult();
            localizerPose = poseProvider.getNewestPose(latestResult).map(Pose3d::toPose2d);
            isUsingLocalizer = decision.isUsingLocalizer() && localizerPose.isPresent();
            showTurnedCameras();
            SmartDashboard.putString("Localization/Fallback Reason", decision.reason().name());
        }
        cycleID++;
        publish();
    }

    /**
     * Sets the localizer's pose, such as at the start of autonomous. Its history before it is discarded. The drivetrain's own pose is set
     * separately, with {@link Drivetrain#resetPose}.
     *
     * @param robotPose the robot's pose now
     */
    public void resetPose(Pose2d robotPose) {
        if (config == null) {
            // Before the localizer starts, the drivetrain's own odometry carries the reset forward (see startWithReadyCameras).
            wasResetBeforeStart = true;
            return;
        }
        setReset(robotPose);
        // Code that resets and then reads the pose in the same loop, as a path follower does, gets the new one.
        if (isUsingLocalizer)
            localizerPose = Optional.of(robotPose);
    }

    /**
     * @return the pose the robot uses: the localizer's, brought forward to the newest odometry, while it is usable; otherwise the
     * drivetrain's own estimate
     */
    public Pose2d getRobotPose() {
        return isUsingLocalizer ? localizerPose.orElseThrow() : drivetrain.getState().Pose;
    }

    /**
     * @return the localizer's own pose, brought forward to the newest odometry, or nothing before it has one
     */
    public Optional<Pose2d> getLocalizerPose() {
        return localizerPose;
    }

    /**
     * @return the newest result's health, or LOST before there is a result
     */
    public Health getHealth() {
        return latestResult == null ? Health.LOST : latestResult.health();
    }

    /**
     * Runs on the drivetrain's odometry thread, at the odometry rate. The drivetrain's timestamps are on Phoenix's clock, and the localizer
     * takes every time on the FPGA clock, which PhotonVision's capture times use. The gyro's pitch, roll and acceleration let the step
     * builder flag collisions and tipping.
     */
    private void addOdometrySample(SwerveDriveState state) {
        BaseStatusSignal.refreshAll(pitch, roll, accelerationX, accelerationY);
        final double timestampSeconds = state.Timestamp + fpgaMinusPhoenixSeconds;
        odometrySteps.addAll(odometryStepBuilder.addSamples(
                new SwerveModulePosition[][]{state.ModulePositions},
                new Rotation2d[]{state.RawHeading},
                new double[]{timestampSeconds},
                new double[]{pitch.getValueAsDouble()},
                new double[]{roll.getValueAsDouble()},
                // In g, Phoenix's unit for the Pigeon's acceleration.
                new double[]{Math.hypot(accelerationX.getValueAsDouble(), accelerationY.getValueAsDouble())}
        ));
    }

    /**
     * Starts the localizer once every camera has reported its calibration, or after the timeout with the cameras that have, from the saved
     * map when there is one. A camera that reports later starts it again, with that camera too: PhotonVision often connects long after robot
     * code starts, and the cameras are part of the config a localizer is created from. What it learned since the start is then learned again.
     */
    private void startWithReadyCameras() {
        final long readyCameraCount = Arrays.stream(LocalizationConstants.CAMERAS).filter(LocalizationCamera::hasCalibration).count();
        final boolean hasEveryCamera = readyCameraCount == LocalizationConstants.CAMERAS.length;
        final boolean hasTimedOut = Timer.getFPGATimestamp() - creationTimeSeconds > LocalizationConstants.CAMERA_CALIBRATION_TIMEOUT_SECONDS;
        final int startedCameraCount = config == null ? 0 : config.cameras.size();
        if (readyCameraCount <= startedCameraCount || (!hasEveryCamera && !hasTimedOut))
            return;

        final GTSAMLocalizerConfig newConfig = GTSAMLocalizerConfig.createFromLayout(LocalizationConstants.FIELD_LAYOUT);
        // Not used by the localizer: a batch file carries them for gtsamcalibrator swerve.
        newConfig.swerveModuleLocations = drivetrain.getModuleLocations();
        if (LocalizationConstants.SHOULD_LEARN_FIELD)
            newConfig.tagEstimation = TagEstimationConfig.createLearn();
        for (LocalizationCamera camera : LocalizationConstants.CAMERAS) {
            final Optional<CameraConfig> cameraConfig = camera.createConfig();
            cameraConfig.ifPresent(value -> newConfig.cameras.put(camera.getCameraID(), value));
        }
        if (LocalizationConstants.SHOULD_LEARN_CAMERA_MOUNTS) {
            for (CameraConfig cameraConfig : newConfig.cameras.values()) {
                // Each mount starts from the configured one, with a prior of 1 cm and 1 degree around it; the time offset with it, since
                // a late camera otherwise looks like a turned one.
                cameraConfig.mountMode = EstimationMode.ESTIMATED;
                cameraConfig.timeOffsetMode = EstimationMode.ESTIMATED;
            }
        }
        if (!hasEveryCamera)
            DriverStation.reportWarning("GTSAMLocalizer starts with the cameras " + newConfig.cameras.keySet() + " of " +
                    LocalizationConstants.CAMERAS.length + "; the others have not reported a calibration", false);
        config = newConfig;
        mapText = readMap();
        startRunner();
        if (resetForNextBatch == null)
            setResetToKnownPose();
    }

    /**
     * Gives a localizer that just started the pose the robot uses: the one before it had, or the drivetrain's own, which has followed the
     * robot since a reset made before the first start.
     */
    private void setResetToKnownPose() {
        final Optional<Pose3d> usedPose = isUsingLocalizer ? poseProvider.getNewestPose(latestResult) : Optional.empty();
        if (usedPose.isPresent()) {
            setReset(usedPose.get().toPose2d());
        } else if (latestResult != null || wasResetBeforeStart) {
            resetForNextBatch = createResetFromDrivetrain();
            poseProvider.addReset(cycleID, resetForNextBatch);
        }
    }

    /**
     * Starts a localizer from the config and the map, and asks for its warnings, which are reported once the runner has them.
     */
    private void startRunner() {
        runner.start(config, mapText);
        runnerWarnings = runner.getWarnings();
    }

    /**
     * Reports the running localizer's warnings about its config and map, such as a map text it cannot read, once: the runner has them
     * after the localizer started, and nothing waits for them on the robot loop.
     */
    private void reportRunnerWarnings() {
        if (runnerWarnings == null || !runnerWarnings.isDone())
            return;
        if (!runnerWarnings.isCompletedExceptionally())
            runnerWarnings.join().forEach(warning -> DriverStation.reportWarning("GTSAMLocalizer: " + warning, false));
        runnerWarnings = null;
    }

    /**
     * Shows an alert while a camera is turned on its mount, as after a hit. The localizer uses its frames as before; the documentation's
     * cameras page has what else robot code can do, and when the check is wrong, such as while a robot with one camera is on a bump.
     */
    private void showTurnedCameras() {
        final List<Integer> cameraIDs = latestResult == null ? List.of() : latestResult.turnedCameras().stream().map(TurnedCamera::cameraID).toList();
        turnedCameraAlert.setText("Cameras turned on their mounts: " + cameraIDs);
        turnedCameraAlert.set(!cameraIDs.isEmpty());
    }

    /**
     * Sets the next batch's reset, at the newest odometry time: the pose it sets is the robot's pose at the newest odometry sample.
     */
    private void setReset(Pose2d robotPose) {
        takeOdometrySteps();
        final double timeSeconds = poseProvider.getNewestOdometryTimeSeconds().orElse(Timer.getFPGATimestamp());
        resetForNextBatch = new PoseReset(timeSeconds, new Pose3d(robotPose), LocalizationConstants.RESET_STANDARD_DEVIATIONS);
        poseProvider.addReset(cycleID, resetForNextBatch);
    }

    /**
     * @return a reset to the drivetrain's own pose, at the time of the drivetrain's state it comes from
     */
    private PoseReset createResetFromDrivetrain() {
        final SwerveDriveState state = drivetrain.getState();
        return new PoseReset(state.Timestamp + fpgaMinusPhoenixSeconds, new Pose3d(state.Pose), LocalizationConstants.RESET_STANDARD_DEVIATIONS);
    }

    /**
     * Takes the steps the odometry thread made since the last call, for the next batch and for the pose provider.
     */
    private void takeOdometrySteps() {
        for (OdometryStep step = odometrySteps.poll(); step != null; step = odometrySteps.poll()) {
            stepsForNextBatch.add(step);
            poseProvider.addOdometry(step);
        }
    }

    /**
     * Feeds a camera's multi-tag pose solve to the drivetrain's own estimator, the fallback, which takes times on Phoenix's clock.
     */
    private void addToDrivetrainEstimator(PoseCandidate poseSolve) {
        drivetrain.addVisionMeasurement(poseSolve.fieldToRobot().toPose2d(), Utils.fpgaToCurrentTime(poseSolve.timeSeconds()),
                LocalizationConstants.POSE_SOLVE_STANDARD_DEVIATIONS);
    }

    private String readMap() {
        if (!Files.exists(LocalizationConstants.MAP_PATH))
            return "";
        try {
            return Files.readString(LocalizationConstants.MAP_PATH);
        } catch (IOException exception) {
            DriverStation.reportWarning("The map " + LocalizationConstants.MAP_PATH + " cannot be read, so the field layout is used: " + exception, false);
            return "";
        }
    }

    /**
     * Saves what the localizer has learned, once every batch submitted so far is solved. Copy the file into src/main/deploy/gtsam/map.txt to
     * start from it.
     */
    private void saveMap() {
        runner.exportMap().thenAccept(text -> {
            if (text.isEmpty())
                return;
            try {
                Files.createDirectories(LocalizationConstants.SAVED_MAP_PATH.getParent());
                Files.writeString(LocalizationConstants.SAVED_MAP_PATH, text);
            } catch (IOException exception) {
                DriverStation.reportWarning("The map cannot be saved to " + LocalizationConstants.SAVED_MAP_PATH + ": " + exception, false);
            }
        });
    }

    /**
     * Saves every estimated quantity's start value, estimate and standard deviations, such as the learned camera mounts, to review before
     * copying the values into the constants.
     */
    private void saveCalibration() {
        runner.exportCalibrationJson().thenAccept(json -> {
            if (json.isEmpty())
                return;
            try {
                Files.createDirectories(LocalizationConstants.SAVED_CALIBRATION_PATH.getParent());
                Files.writeString(LocalizationConstants.SAVED_CALIBRATION_PATH, json);
            } catch (IOException exception) {
                DriverStation.reportWarning("The calibration cannot be saved to " + LocalizationConstants.SAVED_CALIBRATION_PATH + ": " + exception,
                        false);
            }
        });
    }

    private void publish() {
        final Pose2d robotPose = getRobotPose();
        final Pose2d drivetrainPose = drivetrain.getState().Pose;
        field.setRobotPose(robotPose);
        field.getObject("Drivetrain estimate").setPose(drivetrainPose);
        robotPosePublisher.set(robotPose);
        drivetrainPosePublisher.set(drivetrainPose);
        localizerPose.ifPresent(pose -> {
            field.getObject("Localizer").setPose(pose);
            localizerPosePublisher.set(pose);
        });
        SmartDashboard.putBoolean("Localization/Is Using Localizer", isUsingLocalizer);
        SmartDashboard.putString("Localization/Health", getHealth().name());
        if (LocalizationConstants.SHOULD_LEARN_FIELD && latestResult != null)
            latestResult.estimationReport().ifPresent(this::publishLearnedTags);
    }

    /**
     * Publishes the tag poses the localizer is learning, for AdvantageScope's 3D field. A result carries a report only once per report
     * interval, and the published poses stay in between.
     */
    private void publishLearnedTags(EstimationReport report) {
        final Pose3d[] tagPoses = report.quantities().stream()
                .filter(quantity -> quantity.kind() == QuantityKind.TAG_POSE)
                .map(quantity -> toPose3d(quantity.value()))
                .toArray(Pose3d[]::new);
        if (tagPoses.length > 0)
            learnedTagPosesPublisher.set(tagPoses);
    }

    /**
     * @param pose a tag pose estimate's values: x, y and z in meters, then roll, pitch and yaw in radians
     */
    private static Pose3d toPose3d(List<Double> pose) {
        return new Pose3d(pose.get(0), pose.get(1), pose.get(2), new Rotation3d(pose.get(3), pose.get(4), pose.get(5)));
    }

    private static StructPublisher<Pose2d> createPosePublisher(String name) {
        return NetworkTableInstance.getDefault().getStructTopic("Localization/" + name, Pose2d.struct).publish();
    }
}
