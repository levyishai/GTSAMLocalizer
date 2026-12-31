package frc.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder;
import com.levyishai.gtsamlocalizer.GTSAMSmartPoseProvider;
import com.levyishai.gtsamlocalizer.OdometryStep;
import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.PoseReset;
import com.levyishai.gtsamlocalizer.TagFrame;
import com.levyishai.gtsamlocalizer.TagObservation;
import com.levyishai.gtsamlocalizer.config.CameraConfig;
import com.levyishai.gtsamlocalizer.config.EstimationMode;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.config.TagEstimationConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.runner.FallbackDecision;
import com.levyishai.gtsamlocalizer.runner.GTSAMFallbackPolicy;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Runs GTSAMLocalizer next to the drive's own pose estimator, and decides each cycle whether the
 * robot uses the localizer's pose.
 *
 * <p>Every batch is built on the robot loop's thread, from values AdvantageKit logs as inputs: the
 * odometry samples with the gyro's pitch, roll and acceleration, and each camera's raw tag corners
 * and pose solves. So a replay rebuilds the same batches, and with the runner's status logged as an
 * input too, makes the same decisions.
 */
public class Localizer {
  private final LocalizerIO io;
  private final LocalizerIOInputsAutoLogged inputs = new LocalizerIOInputsAutoLogged();
  private final Translation2d[] moduleLocations;
  private final Transform3d[] robotToCameras;
  private final double[] timeOffsetsSeconds;
  private final AprilTagFieldLayout fieldLayout;
  private final GTSAMOdometryStepBuilder odometryStepBuilder;
  private final GTSAMFallbackPolicy fallbackPolicy = new GTSAMFallbackPolicy();
  private final GTSAMSmartPoseProvider poseProvider =
      new GTSAMSmartPoseProvider(
          LocalizerConstants.POSE_HISTORY_SECONDS, LocalizerConstants.ODOMETRY_SCALE);
  private final List<TagFrame> framesForNextBatch = new ArrayList<>();
  private final List<PoseCandidate> candidatesForNextBatch = new ArrayList<>();
  private final double[][] cameraMatrices;
  private final double[][] distortionCoefficients;
  private GTSAMLocalizerConfig config = null;
  private PoseReset resetForNextBatch = null;
  private boolean wasResetBeforeStart = false;
  private double firstUpdateTimeSeconds = Double.NaN;
  private long cycleID = 0;
  private GTSAMLocalizerResult latestResult = null;
  private Optional<Pose2d> usablePose = Optional.empty();
  /** The running localizer's warnings that were reported, so each is reported once. */
  private final Set<String> reportedWarnings = new HashSet<>();

  /**
   * The dashboard switch that turns the localizer's pose off, for the drive's own estimator alone.
   * AdvantageKit logs its value, so a replay makes the same decisions.
   */
  private final LoggedNetworkBoolean shouldUseLocalizer =
      new LoggedNetworkBoolean("/SmartDashboard/Localizer/Use Localizer", true);

  /**
   * @param io the localizer's IO
   * @param moduleLocations the swerve modules' locations, in the order of the wheel positions
   * @param robotToCameras each camera's pose on the robot, by camera index
   * @param timeOffsetsSeconds how much later each camera's frames were really taken than their
   *     timestamps say, by camera index
   * @param fieldLayout the field's tags
   */
  public Localizer(
      LocalizerIO io,
      Translation2d[] moduleLocations,
      Transform3d[] robotToCameras,
      double[] timeOffsetsSeconds,
      AprilTagFieldLayout fieldLayout) {
    this.io = io;
    this.moduleLocations = moduleLocations;
    this.robotToCameras = robotToCameras;
    this.timeOffsetsSeconds = timeOffsetsSeconds;
    this.fieldLayout = fieldLayout;
    this.odometryStepBuilder =
        new GTSAMOdometryStepBuilder(moduleLocations, LocalizerConstants.ODOMETRY_STEP_CONFIG);
    this.cameraMatrices = new double[robotToCameras.length][];
    this.distortionCoefficients = new double[robotToCameras.length][];
  }

  /**
   * Adds a camera's frames, pose solves and calibration from this cycle's logged inputs, for the
   * next batch.
   *
   * @param cameraIndex the camera's index, which is its ID in the localizer's config
   * @param cameraInputs the camera's inputs
   */
  public void addCameraInputs(int cameraIndex, VisionIO.VisionIOInputs cameraInputs) {
    readCalibration(cameraIndex, cameraInputs);
    addFrames(cameraIndex, cameraInputs);
    addPoseCandidates(cameraIndex, cameraInputs);
  }

  /**
   * Runs one cycle: builds the batch from this cycle's odometry samples and the camera inputs added
   * since the previous cycle, reads the localizer's newest result, decides whether the robot uses
   * it, and hands the batch over. Call it once per cycle.
   *
   * @param wheelPositions the module positions of each odometry sample
   * @param gyroYaws the gyro's yaw at each sample
   * @param timestamps the time of each sample, in FPGA seconds
   * @param pitchDegrees the gyro's pitch at each sample, or an empty array when unknown
   * @param rollDegrees the gyro's roll at each sample, or an empty array when unknown
   * @param horizontalAccelerationsG the gyro's horizontal acceleration magnitude at each sample, in
   *     g, or an empty array when unknown
   * @param estimatorPose the drive's own estimated pose now
   */
  public void update(
      SwerveModulePosition[][] wheelPositions,
      Rotation2d[] gyroYaws,
      double[] timestamps,
      double[] pitchDegrees,
      double[] rollDegrees,
      double[] horizontalAccelerationsG,
      Pose2d estimatorPose) {
    final double timeSeconds = Logger.getTimestamp() / 1e6;
    if (Double.isNaN(firstUpdateTimeSeconds)) {
      firstUpdateTimeSeconds = timeSeconds;
    }
    final List<OdometryStep> steps =
        odometryStepBuilder.addSamples(
            wheelPositions,
            gyroYaws,
            timestamps,
            pitchDegrees,
            rollDegrees,
            horizontalAccelerationsG);
    steps.forEach(poseProvider::addOdometry);
    if (shouldStartWithReadyCameras(timeSeconds)) {
      startWithReadyCameras(estimatorPose);
    }

    io.updateInputs(inputs);
    Logger.processInputs("Localizer", inputs);
    reportNewWarnings();
    latestResult = inputs.status.latestResult();
    final FallbackDecision decision =
        fallbackPolicy.update(shouldUseLocalizer.get(), inputs.status);
    if (decision.shouldRestart() && config != null) {
      start();
      setReset(estimatorPose);
    }

    final GTSAMCycleBatch batch = createBatch(timeSeconds, steps);
    if (config != null) {
      io.submit(batch);
    }
    cycleID++;

    // The result's pose is a loop or more old, so the pose to use and to log is brought forward to
    // the newest odometry.
    final Optional<Pose2d> newestPose =
        poseProvider.getNewestPose(latestResult).map(Pose3d::toPose2d);
    usablePose = decision.isUsingLocalizer() ? newestPose : Optional.empty();
    LocalizerLogger.log(this, decision, newestPose, latestResult);
  }

  /**
   * Sets the localizer's pose, such as at the start of autonomous. Its history before it is
   * discarded.
   *
   * @param robotPose the robot's pose now
   */
  public void resetPose(Pose2d robotPose) {
    if (config == null) {
      // Before the localizer starts, the drive's estimator carries the reset forward.
      wasResetBeforeStart = true;
      return;
    }
    setReset(robotPose);
    // Code that resets and then reads the pose in the same loop, as PathPlanner does, gets the new
    // one.
    if (usablePose.isPresent()) {
      usablePose = Optional.of(robotPose);
    }
  }

  /** Returns the localizer's pose, brought forward to the newest odometry, while it is usable. */
  public Optional<Pose2d> getUsablePose() {
    return usablePose;
  }

  /** Returns whether a localizer runs: false until the cameras have reported their calibrations. */
  boolean hasStarted() {
    return config != null;
  }

  /**
   * Returns whether the gyro's pitch, roll or acceleration showed a collision or tipping during the
   * last cycle's odometry samples, or shortly before them.
   */
  public boolean wasCollisionDetected() {
    return odometryStepBuilder.wasCollisionDetected();
  }

  /**
   * Saves the tags the localizer has learned as a WPILib field layout, for the whole robot to use.
   */
  public void saveLayout() {
    io.saveLayout();
  }

  /** Saves every estimated quantity, such as the learned camera mounts, as JSON. */
  public void saveCalibration() {
    io.saveCalibration();
  }

  private void readCalibration(int cameraIndex, VisionIO.VisionIOInputs cameraInputs) {
    if (cameraInputs.cameraMatrix.length == 9 && cameraInputs.distortionCoefficients.length == 8) {
      cameraMatrices[cameraIndex] = cameraInputs.cameraMatrix.clone();
      distortionCoefficients[cameraIndex] = cameraInputs.distortionCoefficients.clone();
    }
  }

  /** The inputs hold every frame's tags one after the other, with how many tags each frame has. */
  private void addFrames(int cameraIndex, VisionIO.VisionIOInputs cameraInputs) {
    int firstTag = 0;
    for (int frame = 0; frame < cameraInputs.frameTagCounts.length; frame++) {
      final int endTag = firstTag + cameraInputs.frameTagCounts[frame];
      final List<TagObservation> tags = new ArrayList<>();
      for (int tag = firstTag; tag < endTag; tag++) {
        tags.add(createTagObservation(cameraInputs, tag));
      }
      framesForNextBatch.add(new TagFrame(cameraIndex, cameraInputs.frameTimestamps[frame], tags));
      firstTag = endTag;
    }
  }

  private static TagObservation createTagObservation(
      VisionIO.VisionIOInputs cameraInputs, int tag) {
    return new TagObservation(
        cameraInputs.frameTagIds[tag],
        Arrays.copyOfRange(cameraInputs.frameTagCorners, tag * 8, tag * 8 + 8));
  }

  /**
   * Adds the camera's own pose solves, which the localizer uses only to recover when it is lost.
   * Not MegaTag 2's: it takes the robot's rotation, so it cannot correct a wrong one.
   */
  private void addPoseCandidates(int cameraIndex, VisionIO.VisionIOInputs cameraInputs) {
    for (PoseObservation observation : cameraInputs.poseObservations) {
      if (observation.type() != PoseObservationType.MEGATAG_2) {
        candidatesForNextBatch.add(
            new PoseCandidate(
                cameraIndex,
                observation.timestamp(),
                observation.pose(),
                observation.ambiguity(),
                observation.tagCount()));
      }
    }
  }

  private GTSAMCycleBatch createBatch(double timeSeconds, List<OdometryStep> steps) {
    final GTSAMCycleBatch batch = new GTSAMCycleBatch(cycleID, timeSeconds);
    steps.forEach(batch::addOdometry);
    framesForNextBatch.forEach(batch::addTagFrame);
    candidatesForNextBatch.forEach(batch::addPoseCandidate);
    framesForNextBatch.clear();
    candidatesForNextBatch.clear();
    if (resetForNextBatch != null) {
      batch.addReset(resetForNextBatch);
    }
    resetForNextBatch = null;
    return batch;
  }

  /**
   * The localizer starts once every camera has reported its calibration, or after the timeout with
   * the cameras that have. A camera that reports later starts it again, with that camera too:
   * cameras often connect long after robot code starts, and they are part of the config a localizer
   * is created from. What it learned since the start is then learned again.
   */
  private boolean shouldStartWithReadyCameras(double timeSeconds) {
    final long readyCameraCount = Arrays.stream(cameraMatrices).filter(Objects::nonNull).count();
    final int startedCameraCount = config == null ? 0 : config.cameras.size();
    final boolean hasTimedOut =
        timeSeconds - firstUpdateTimeSeconds
            > LocalizerConstants.CAMERA_CALIBRATION_TIMEOUT_SECONDS;
    return readyCameraCount > startedCameraCount
        && (readyCameraCount == robotToCameras.length || hasTimedOut);
  }

  private void startWithReadyCameras(Pose2d estimatorPose) {
    config = createConfig();
    if (config.cameras.size() < robotToCameras.length) {
      DriverStation.reportWarning(
          "GTSAMLocalizer starts with the cameras "
              + config.cameras.keySet()
              + " of "
              + robotToCameras.length
              + "; the others have not reported a calibration",
          false);
    }
    start();
    if (resetForNextBatch == null) {
      setResetToKnownPose(estimatorPose);
    }
  }

  private GTSAMLocalizerConfig createConfig() {
    final GTSAMLocalizerConfig newConfig = GTSAMLocalizerConfig.createFromLayout(fieldLayout);
    newConfig.odometryScale = LocalizerConstants.ODOMETRY_SCALE;
    // Not used by the localizer: a batch file carries them for gtsamcalibrator swerve.
    newConfig.swerveModuleLocations = moduleLocations;
    if (LocalizerConstants.SHOULD_LEARN_FIELD) {
      newConfig.tagEstimation = TagEstimationConfig.createLearn();
    }
    for (int camera = 0; camera < robotToCameras.length; camera++) {
      if (cameraMatrices[camera] != null) {
        newConfig.cameras.put(camera, createCameraConfig(camera));
      }
    }
    return newConfig;
  }

  private CameraConfig createCameraConfig(int camera) {
    final CameraConfig cameraConfig = new CameraConfig();
    cameraConfig.robotToCamera = robotToCameras[camera];
    cameraConfig.timeOffsetSeconds = timeOffsetsSeconds[camera];
    cameraConfig.setIntrinsics(cameraMatrices[camera], distortionCoefficients[camera]);
    if (LocalizerConstants.SHOULD_LEARN_CAMERA_MOUNTS) {
      // The mount starts from the configured one, with a prior of 1 cm and 1 degree around it; the
      // time offset with it, since a late camera otherwise looks like a turned one.
      cameraConfig.mountMode = EstimationMode.ESTIMATED;
      cameraConfig.timeOffsetMode = EstimationMode.ESTIMATED;
    }
    return cameraConfig;
  }

  /**
   * Gives a localizer that just started the pose the robot uses: the one before it had, or the
   * drive's estimated pose, which has followed the robot since a reset made before the first start.
   */
  private void setResetToKnownPose(Pose2d estimatorPose) {
    final Optional<Pose3d> usedPose =
        usablePose.isPresent() ? poseProvider.getNewestPose(latestResult) : Optional.empty();
    if (usedPose.isPresent()) {
      setReset(usedPose.get().toPose2d());
    } else if (latestResult != null || wasResetBeforeStart) {
      setReset(estimatorPose);
    }
  }

  /**
   * Sets the next batch's reset, at the newest odometry time: the pose it sets is the robot's pose
   * at the newest odometry sample.
   */
  private void setReset(Pose2d robotPose) {
    final double timeSeconds =
        poseProvider.getNewestOdometryTimeSeconds().orElse(Logger.getTimestamp() / 1e6);
    resetForNextBatch =
        new PoseReset(
            timeSeconds, new Pose3d(robotPose), LocalizerConstants.RESET_STANDARD_DEVIATIONS);
    poseProvider.addReset(cycleID, resetForNextBatch);
  }

  /**
   * Starts a localizer from the config, replacing a running one. The new localizer's warnings are
   * its own, so they are reported even when the one before it gave the same ones.
   */
  private void start() {
    reportedWarnings.clear();
    io.start(config);
  }

  /**
   * Reports each warning of the running localizer once, such as settings that trade off. The
   * warnings are a logged input, so a replay reports the same ones.
   */
  private void reportNewWarnings() {
    for (String warning : inputs.warnings) {
      if (reportedWarnings.add(warning)) {
        DriverStation.reportWarning("GTSAMLocalizer: " + warning, false);
      }
    }
  }
}
