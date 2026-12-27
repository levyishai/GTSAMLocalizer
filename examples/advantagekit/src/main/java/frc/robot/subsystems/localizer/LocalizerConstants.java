package frc.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.wpilibj.Filesystem;
import java.nio.file.Path;

public class LocalizerConstants {
  /** The map the localizer starts from, when there is one: a map saved in practice. */
  public static final Path MAP_PATH =
      Filesystem.getDeployDirectory().toPath().resolve("gtsam").resolve("map.txt");

  /**
   * Whether a replay solves the batches again, next to the logged results, to try new settings on a
   * log. The robot code uses the logged results either way.
   */
  public static final boolean SHOULD_RESOLVE_IN_REPLAY = false;

  /** Where a re-solving replay writes its batches for gtsamcalibrator, or null for nowhere. */
  public static final Path RESOLVE_BATCH_FILE_PATH = null;

  /**
   * The localizer starts once every camera has reported its calibration, or after this long with
   * the cameras that have.
   */
  static final double CAMERA_CALIBRATION_TIMEOUT_SECONDS = 10;

  /** How well a pose reset knows the robot's pose. */
  static final PoseStandardDeviations RESET_STANDARD_DEVIATIONS =
      new PoseStandardDeviations(0.05, 0.05, 0.01, 0.01, 0.01, Math.toRadians(2));

  /**
   * The odometry noise formula and its thresholds. These are the library's starting values;
   * gtsamcalibrator odometry --fit-noise (or robot --fit-noise, at home) fits them from logs.
   */
  static final OdometryStepConfig ODOMETRY_STEP_CONFIG = new OdometryStepConfig();

  /** How much odometry the pose provider keeps, to bring a result forward to now. */
  static final double POSE_HISTORY_SECONDS = 1.0;
}
