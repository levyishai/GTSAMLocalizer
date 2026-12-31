package frc.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.wpilibj.Filesystem;
import java.nio.file.Path;

public class LocalizerConstants {
  /**
   * Where the dashboard's save button writes the learned tags, as a WPILib field layout. Copied to
   * src/main/deploy/gtsam/layout.json, the whole robot uses it (see VisionConstants).
   */
  public static final Path SAVED_LAYOUT_PATH =
      Filesystem.getOperatingDirectory().toPath().resolve("gtsam").resolve("learned-layout.json");

  /** Where the dashboard's save button writes every estimated quantity, as JSON. */
  public static final Path SAVED_CALIBRATION_PATH =
      Filesystem.getOperatingDirectory().toPath().resolve("gtsam").resolve("calibration.json");

  /**
   * Whether a coprocessor that runs the gtsamlocalizer-coprocessor program solves instead of the
   * robot: RobotContainer then creates LocalizerIOCoprocessor instead of LocalizerIOReal. To
   * simulate with it, run the program on the computer too: gtsamlocalizer-coprocessor --server
   * 127.0.0.1.
   */
  public static final boolean SHOULD_USE_COPROCESSOR = false;

  /**
   * Whether a replay solves the batches again, next to the logged results, to try new settings on a
   * log. The robot code uses the logged results either way.
   */
  public static final boolean SHOULD_RESOLVE_IN_REPLAY = false;

  /** Where a re-solving replay writes its batches for gtsamcalibrator, or null for nowhere. */
  public static final Path RESOLVE_BATCH_FILE_PATH = null;

  /**
   * Whether the localizer learns the field's tag poses as it drives, for practice on a field whose
   * tags may be off the layout. In matches, keep it false and use the learned layout.
   */
  static final boolean SHOULD_LEARN_FIELD = false;

  /**
   * Whether the localizer learns the cameras' mounts and time offsets as it drives, from the
   * configured ones. gtsamcalibrator, from a log, is the better tool for them; this is for checking
   * a mount after a hit, say. Copy the learned values from the saved calibration into
   * VisionConstants and turn it off again.
   */
  static final boolean SHOULD_LEARN_CAMERA_MOUNTS = false;

  /**
   * The localizer starts once every camera has reported its calibration, or after this long with
   * the cameras that have.
   */
  static final double CAMERA_CALIBRATION_TIMEOUT_SECONDS = 10;

  /** How well a pose reset knows the robot's pose. */
  static final PoseStandardDeviations RESET_STANDARD_DEVIATIONS =
      new PoseStandardDeviations(0.05, 0.05, 0.01, 0.01, 0.01, Math.toRadians(2));

  /**
   * How many times farther the robot really moves than its wheels report, as gtsamcalibrator
   * measures it from turning in place.
   */
  static final double ODOMETRY_SCALE = 1;

  /**
   * The odometry noise formula and its thresholds. Most teams can keep the library's values;
   * gtsamcalibrator's --fit-noise fits them from logs.
   */
  static final OdometryStepConfig ODOMETRY_STEP_CONFIG = new OdometryStepConfig();

  /** How much odometry the pose provider keeps, to bring a result forward to now. */
  static final double POSE_HISTORY_SECONDS = 1.0;
}
