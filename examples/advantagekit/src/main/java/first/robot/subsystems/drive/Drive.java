// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot.subsystems.drive;

import static org.wpilib.units.Units.*;

import first.robot.Constants;
import first.robot.Constants.Mode;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.localizer.Localizer;
import first.robot.subsystems.localizer.LocalizerIO;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIO;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.util.Alert;
import org.wpilib.util.UsageReporting;

public class Drive extends SubsystemBase {
  // TunerConstants doesn't include these constants, so they are declared locally
  static final double ODOMETRY_FREQUENCY = 200.0;
  public static final double DRIVE_BASE_RADIUS =
      Math.max(
          Math.max(
              Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
              Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
          Math.max(
              Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
              Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert =
      new Alert("Disconnected gyro, using kinematics as fallback.", Alert.Level.HIGH);

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());
  private Rotation2d rawGyroRotation = Rotation2d.ZERO;
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, Pose2d.ZERO);

  // GTSAMLocalizer: the localizer, whose pose the robot uses while it is usable, with the estimator
  // above as its fallback; and the pose from the wheels and gyro alone, which in simulation (no
  // wheel slip) is where the robot really is
  private final Localizer localizer;
  private final SwerveDriveOdometry wheelOdometry =
      new SwerveDriveOdometry(kinematics, rawGyroRotation, lastModulePositions);

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO,
      LocalizerIO localizerIO) {
    this.gyroIO = gyroIO;
    this.localizer =
        new Localizer(
            localizerIO,
            getModuleTranslations(),
            new Transform3d[] {VisionConstants.robotToCamera0, VisionConstants.robotToCamera1},
            VisionConstants.field);
    modules[0] = new Module(flModuleIO, 0, TunerConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, TunerConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, TunerConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, TunerConstants.BackRight);

    // Usage reporting for swerve template
    UsageReporting.reportUsage("AdvantageKit/Template/TalonFXSwerve", "");

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                null,
                state -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                voltage -> runCharacterization(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    odometryLock.lock(); // Prevents odometry updates while reading data
    try {
      gyroIO.updateInputs(gyroInputs);
      Logger.processInputs("Drive/Gyro", gyroInputs);
      for (var module : modules) {
        module.periodic();
      }
    } finally {
      odometryLock.unlock();
    }

    // Stop moving when disabled
    if (RobotState.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    // Log empty setpoint velocities when disabled
    if (RobotState.isDisabled()) {
      Logger.recordOutput("SwerveModuleVelocities/Setpoints", new SwerveModuleVelocity[] {});
      Logger.recordOutput(
          "SwerveModuleVelocities/SetpointsOptimized", new SwerveModuleVelocity[] {});
    }

    // Update odometry
    double[] sampleTimestamps =
        modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;
    SwerveModulePosition[][] samplePositions = new SwerveModulePosition[sampleCount][];
    Rotation2d[] sampleRotations = new Rotation2d[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] =
            new SwerveModulePosition(
                modulePositions[moduleIndex].distance - lastModulePositions[moduleIndex].distance,
                modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      // Update gyro angle
      if (gyroInputs.connected && gyroInputs.odometryYawPositions.length == sampleCount) {
        // Use the real gyro angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // Use the angle delta from the kinematics and module deltas
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Apply update
      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
      wheelOdometry.update(rawGyroRotation, modulePositions);
      samplePositions[i] = modulePositions;
      sampleRotations[i] = rawGyroRotation;
    }

    // GTSAMLocalizer: this cycle's odometry samples. The cameras' inputs it adds are the previous
    // cycle's, since Drive.periodic runs before Vision.periodic: a frame still attaches at its own
    // capture time, so this costs one cycle of latency, not accuracy, and a replay runs in the same
    // order. (After a gyro disconnects and reconnects, rawGyroRotation jumps; a jump under
    // maximumOdometryStepRadians reaches the localizer as rotation.) The gyro's pitch, roll and
    // acceleration go with the samples while it is connected, so the localizer's odometry flags
    // collisions and tipping
    double[] noQualitySignals = new double[] {};
    localizer.update(
        samplePositions,
        sampleRotations,
        sampleTimestamps,
        gyroInputs.connected ? gyroInputs.odometryPitchDegrees : noQualitySignals,
        gyroInputs.connected ? gyroInputs.odometryRollDegrees : noQualitySignals,
        gyroInputs.connected ? gyroInputs.odometryHorizontalAccelerationsG : noQualitySignals,
        poseEstimator.getEstimatedPosition());

    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.currentMode != Mode.SIM);
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param velocities Velocities in meters/sec
   */
  public void runVelocity(ChassisVelocities velocities) {
    // Calculate module setpoints
    ChassisVelocities discreteChassisVelocities = velocities.discretize(Constants.loopPeriodSecs);
    SwerveModuleVelocity[] setpointVelocities =
        kinematics.toSwerveModuleVelocities(discreteChassisVelocities);
    setpointVelocities =
        SwerveDriveKinematics.desaturateWheelVelocities(
            setpointVelocities,
            velocities,
            getMaxLinearSpeedMetersPerSec(),
            getMaxLinearSpeedMetersPerSec(),
            getMaxAngularSpeedRadPerSec());

    // Log unoptimized setpoints
    Logger.recordOutput("SwerveModuleVelocities/Setpoints", setpointVelocities);
    Logger.recordOutput("SwerveChassisVelocities/Setpoints", discreteChassisVelocities);

    // Send setpoints to modules
    SwerveModuleVelocity[] optimizedSetpointVelocities = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      optimizedSetpointVelocities[i] = modules[i].runVelocity(setpointVelocities[i]);
    }

    // Log optimized setpoints
    Logger.recordOutput("SwerveModuleVelocities/SetpointsOptimized", optimizedSetpointVelocities);
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    runVelocity(new ChassisVelocities());
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = getModuleTranslations()[i].getAngle().orElse(Rotation2d.ZERO);
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction))
        .withName(
            "SysIdQuasistatic"
                + (direction == SysIdRoutine.Direction.FORWARD ? "Forward" : "Reverse"));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.dynamic(direction))
        .withName(
            "SysIdDynamic" + (direction == SysIdRoutine.Direction.FORWARD ? "Forward" : "Reverse"));
  }

  /** Returns the module velocities (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveModuleVelocities/Measured")
  private SwerveModuleVelocity[] getModuleVelocities() {
    SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      velocities[i] = modules[i].getVelocity();
    }
    return velocities;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }

  /** Returns the measured chassis velocities of the robot. */
  @AutoLogOutput(key = "SwerveChassisVelocities/Measured")
  private ChassisVelocities getChassisVelocities() {
    return kinematics.toChassisVelocities(getModuleVelocities());
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the robot's pose: the localizer's while it is usable, otherwise the estimator's. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return localizer.getUsablePose().orElse(poseEstimator.getEstimatedPosition());
  }

  /** Returns the drive's own estimated pose: odometry with the cameras' pose solves. */
  @AutoLogOutput(key = "Odometry/Estimator")
  public Pose2d getEstimatorPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /**
   * Returns the pose from the wheels and gyro alone. In simulation, where the wheels never slip, it
   * is where the robot really is, so the cameras' simulation renders from it.
   */
  public Pose2d getWheelOdometryPose() {
    return wheelOdometry.getPose();
  }

  /**
   * Adds a camera's inputs from this cycle for GTSAMLocalizer.
   *
   * @param cameraIndex the camera's index
   * @param inputs the camera's logged inputs
   */
  public void addLocalizerCameraInputs(int cameraIndex, VisionIO.VisionIOInputs inputs) {
    localizer.addCameraInputs(cameraIndex, inputs);
  }

  /** Saves what GTSAMLocalizer has learned of the field as a map file. */
  public void saveLocalizerMap() {
    localizer.saveMap();
  }

  /** Saves what GTSAMLocalizer has estimated, such as the learned camera mounts, as JSON. */
  public void saveLocalizerCalibration() {
    localizer.saveCalibration();
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Resets the current odometry pose. */
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
    // GTSAMLocalizer: the localizer gets the reset too; in simulation, the robot is placed there
    localizer.resetPose(pose);
    wheelOdometry.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  /**
   * GTSAMLocalizer: places the simulated robot on the field. The robot code is not told, and finds
   * the robot from its cameras as on a real field: a reset here would be missing from a replay of
   * the log, which does not run the simulation.
   */
  public void setSimulatedPose(Pose2d pose) {
    wheelOdometry.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  /** Adds a new timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the maximum linear speed in meters per sec. */
  public double getMaxLinearSpeedMetersPerSec() {
    return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }

  /** Returns the maximum angular speed in radians per sec. */
  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
  }

  /** Returns an array of module translations. */
  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
      new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
      new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
      new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
      new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
    };
  }
}
