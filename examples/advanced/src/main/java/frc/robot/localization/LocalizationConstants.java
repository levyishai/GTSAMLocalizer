package frc.robot.localization;

import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Filesystem;

import java.nio.file.Path;

public class LocalizationConstants {
    public static final AprilTagFieldLayout FIELD_LAYOUT = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    /**
     * The cameras: each one's name in PhotonVision, and its pose on the robot (x forward, y left, z up, from the robot's center on the
     * floor). Set them to your robot's; gtsamcalibrator measures the mounts from a log.
     */
    public static final LocalizationCamera[] CAMERAS = {
            new LocalizationCamera(0, "front-left", new Transform3d(
                    new Translation3d(0.30, 0.25, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(30)))),
            new LocalizationCamera(1, "front-right", new Transform3d(
                    new Translation3d(0.30, -0.25, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(-30)))),
            new LocalizationCamera(2, "back", new Transform3d(
                    new Translation3d(-0.30, 0, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(180))))
    };
    /**
     * The localizer starts once every camera has reported its calibration, or after this long with the cameras that have, so a camera that
     * never connects cannot keep it off.
     */
    static final double CAMERA_CALIBRATION_TIMEOUT_SECONDS = 10;
    /** How well a pose reset knows the robot's pose: the robot placed at its starting pose by hand. */
    static final PoseStandardDeviations RESET_STANDARD_DEVIATIONS = new PoseStandardDeviations(0.05, 0.05, 0.01, 0.01, 0.01, Math.toRadians(2));
    /**
     * The odometry noise formula and its collision and gyro jump thresholds. These are the library's starting values;
     * gtsamcalibrator odometry --fit-noise (or robot --fit-noise, at home) fits them to a robot from its logs, and its report prints
     * the lines to paste here.
     */
    static final OdometryStepConfig ODOMETRY_STEP_CONFIG = new OdometryStepConfig();
    /** How much odometry the pose provider keeps, to bring a result forward to now. */
    static final double POSE_HISTORY_SECONDS = 1.0;
    /**
     * Whether the localizer learns the field's tag poses as it drives, for practice on a field whose tags may be off the layout. In matches,
     * keep it false and load the map learned in practice.
     */
    static final boolean SHOULD_LEARN_FIELD = false;
    /**
     * Whether the localizer learns the cameras' mounts and time offsets as it drives, from the configured ones. gtsamcalibrator, from a
     * log, is the better tool for them; this is for checking a mount after a hit, say. Copy the learned values from the saved calibration
     * into {@link #CAMERAS} and turn it off again.
     */
    static final boolean SHOULD_LEARN_CAMERA_MOUNTS = false;
    /**
     * Whether a coprocessor (a Rubik Pi 3 running gtsamlocalizer-coprocessor --team <your team>) solves instead of the robot, which frees
     * the robot's CPU. To simulate with it, run the program on the computer too: gtsamlocalizer-coprocessor --server 127.0.0.1.
     */
    static final boolean SHOULD_USE_COPROCESSOR = false;
    /** The map the localizer starts from, when there is one: a map saved in practice, copied into src/main/deploy/gtsam/. */
    static final Path MAP_PATH = Filesystem.getDeployDirectory().toPath().resolve("gtsam").resolve("map.txt");
    /** Where the dashboard's save button writes the learned map. */
    static final Path SAVED_MAP_PATH = Filesystem.getOperatingDirectory().toPath().resolve("gtsam").resolve("learned-map.txt");
    /** Where the dashboard's save button writes every estimated quantity, as JSON. */
    static final Path SAVED_CALIBRATION_PATH = Filesystem.getOperatingDirectory().toPath().resolve("gtsam").resolve("calibration.json");
    /** How much the drivetrain's own estimator trusts a camera's multi-tag pose solve: x and y in meters, heading in radians. */
    static final Matrix<N3, N1> POSE_SOLVE_STANDARD_DEVIATIONS = VecBuilder.fill(0.3, 0.3, Math.toRadians(10));
}
