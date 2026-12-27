package first.robot.subsystems.localizer;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.OdometryStep;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIO;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.simulation.SimHooks;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

/** Checks what the localizer hands its IO, with an IO that only records it. */
class LocalizerTest {
  private static final Translation2d[] MODULE_LOCATIONS = {
    new Translation2d(0.3, 0.3),
    new Translation2d(0.3, -0.3),
    new Translation2d(-0.3, 0.3),
    new Translation2d(-0.3, -0.3)
  };
  private static final double[] NO_SIGNALS = {};

  /** Records what the localizer starts and submits. */
  private static class RecordingIO implements LocalizerIO {
    private final List<GTSAMCycleBatch> batches = new ArrayList<>();
    private final List<Integer> startedCameraCounts = new ArrayList<>();
    private int savedMapCount = 0;
    private int savedCalibrationCount = 0;

    @Override
    public void start(GTSAMLocalizerConfig config) {
      startedCameraCounts.add(config.cameras.size());
    }

    @Override
    public void submit(GTSAMCycleBatch batch) {
      batches.add(batch);
    }

    @Override
    public void saveMap() {
      savedMapCount++;
    }

    @Override
    public void saveCalibration() {
      savedCalibrationCount++;
    }
  }

  @BeforeAll
  static void startHAL() {
    assertTrue(HAL.initialize());
    // A robot program registers one itself; without any, the localizer's switch prints a warning
    TunableRegistry.registerBackend("", new MockTunableBackend());
  }

  /**
   * The gyro's pitch, roll and acceleration reach the odometry step builder: a sample past the
   * collision thresholds is flagged and widens its step's standard deviations, and samples without
   * the signals, as in simulation, are not flagged.
   */
  @Test
  void theQualitySignalsFlagACollision() {
    final RecordingIO io = new RecordingIO();
    final Localizer localizer = createStartedLocalizer(io);

    // Samples 10 ms apart, each 1 cm farther forward; a sample's time decides only its step.
    update(localizer, 0, NO_SIGNALS, NO_SIGNALS, NO_SIGNALS);
    assertFalse(localizer.wasCollisionDetected());
    assertEquals(List.of(1), io.startedCameraCounts);

    update(localizer, 2, new double[] {0, 0}, new double[] {0, 0}, new double[] {0.2, 0.3});
    assertFalse(localizer.wasCollisionDetected());
    final double calmStandardDeviationMeters = getNewestStep(io).standardDeviations().x();

    update(localizer, 4, new double[] {0, 0}, new double[] {0, 0}, new double[] {0.2, 4.0});
    assertTrue(localizer.wasCollisionDetected(), "4 g is a collision");
    assertTrue(
        getNewestStep(io).standardDeviations().x() > calmStandardDeviationMeters,
        "a collision widens the step's standard deviations");

    // Long after the collision's hold, a tipped robot is flagged by its pitch alone.
    update(localizer, 200, new double[] {0, 0}, NO_SIGNALS, NO_SIGNALS);
    assertFalse(localizer.wasCollisionDetected());
    update(localizer, 202, new double[] {0, 12}, NO_SIGNALS, NO_SIGNALS);
    assertTrue(localizer.wasCollisionDetected(), "12 degrees of pitch is tipping");
  }

  /**
   * A camera that has not reported its calibration holds the start back only until the timeout, and
   * one that reports it later starts the localizer again, with a reset to the pose known so far.
   */
  @Test
  void aCameraThatConnectsLateIsAdded() {
    final RecordingIO io = new RecordingIO();
    final Localizer localizer =
        new Localizer(
            io,
            MODULE_LOCATIONS,
            new Transform3d[] {VisionConstants.robotToCamera0, VisionConstants.robotToCamera1},
            VisionConstants.field);
    localizer.addCameraInputs(0, createCalibratedCameraInputs());
    localizer.resetPose(Pose2d.ZERO);
    SimHooks.pauseTiming();
    try {
      update(localizer, 0, NO_SIGNALS, NO_SIGNALS, NO_SIGNALS);
      assertEquals(List.of(), io.startedCameraCounts, "the second camera still has time");

      SimHooks.stepTiming(LocalizerConstants.CAMERA_CALIBRATION_TIMEOUT_SECONDS + 1);
      update(localizer, 2, NO_SIGNALS, NO_SIGNALS, NO_SIGNALS);
      update(localizer, 4, NO_SIGNALS, NO_SIGNALS, NO_SIGNALS);
      assertEquals(List.of(1), io.startedCameraCounts);

      localizer.addCameraInputs(1, createCalibratedCameraInputs());
      update(localizer, 6, NO_SIGNALS, NO_SIGNALS, NO_SIGNALS);
      update(localizer, 8, NO_SIGNALS, NO_SIGNALS, NO_SIGNALS);
      assertEquals(List.of(1, 2), io.startedCameraCounts);
      assertEquals(
          List.of(1, 0, 1, 0),
          io.batches.stream().map(batch -> batch.getResets().size()).toList(),
          "each start's first batch has the reset");
    } finally {
      SimHooks.resumeTiming();
    }
  }

  /** The save buttons reach the IO, which is where the files are written. */
  @Test
  void savingGoesThroughTheIO() {
    final RecordingIO io = new RecordingIO();
    final Localizer localizer = createStartedLocalizer(io);
    localizer.saveMap();
    localizer.saveCalibration();
    assertEquals(1, io.savedMapCount);
    assertEquals(1, io.savedCalibrationCount);
  }

  /** Creates a localizer with one camera whose calibration is known, so its first update starts. */
  private static Localizer createStartedLocalizer(LocalizerIO io) {
    final Localizer localizer =
        new Localizer(
            io,
            MODULE_LOCATIONS,
            new Transform3d[] {VisionConstants.robotToCamera0},
            VisionConstants.field);
    localizer.addCameraInputs(0, createCalibratedCameraInputs());
    return localizer;
  }

  private static VisionIO.VisionIOInputs createCalibratedCameraInputs() {
    final VisionIO.VisionIOInputs cameraInputs = new VisionIO.VisionIOInputs();
    cameraInputs.cameraMatrix = new double[] {900, 0, 640, 0, 900, 360, 0, 0, 1};
    cameraInputs.distortionCoefficients = new double[8];
    return cameraInputs;
  }

  /** Runs one cycle with two odometry samples, the robot driving straight forward. */
  private static void update(
      Localizer localizer,
      int firstSample,
      double[] pitchDegrees,
      double[] rollDegrees,
      double[] horizontalAccelerationsG) {
    final SwerveModulePosition[][] wheelPositions = new SwerveModulePosition[2][];
    final double[] timestamps = new double[2];
    for (int sample = 0; sample < 2; sample++) {
      wheelPositions[sample] = new SwerveModulePosition[4];
      for (int module = 0; module < 4; module++) {
        wheelPositions[sample][module] =
            new SwerveModulePosition((firstSample + sample) * 0.01, Rotation2d.ZERO);
      }
      timestamps[sample] = 1 + (firstSample + sample) * 0.01;
    }
    localizer.update(
        wheelPositions,
        new Rotation2d[] {Rotation2d.ZERO, Rotation2d.ZERO},
        timestamps,
        pitchDegrees,
        rollDegrees,
        horizontalAccelerationsG,
        Pose2d.ZERO);
  }

  private static OdometryStep getNewestStep(RecordingIO io) {
    final List<OdometryStep> steps = io.batches.get(io.batches.size() - 1).getOdometry();
    return steps.get(steps.size() - 1);
  }
}
