package frc.robot.localization;

import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

public class LocalizationConstants {
    /**
     * A learned field layout: gtsamcalibrator's layout.json, or the one the dashboard's save button writes, copied to
     * src/main/deploy/gtsam/layout.json. Without the file, the official layout is used.
     */
    static final Path LEARNED_LAYOUT_PATH = Filesystem.getDeployDirectory().toPath().resolve("gtsam").resolve("layout.json");
    public static final AprilTagFieldLayout FIELD_LAYOUT = loadFieldLayout();
    /**
     * The cameras: each one's name in PhotonVision, its pose on the robot (x forward, y left, z up, from the robot's center on the floor)
     * and its time offset in seconds. Set them to your robot's; gtsamcalibrator measures the poses and the time offsets from a log.
     */
    public static final LocalizationCamera[] CAMERAS = {
            new LocalizationCamera(0, "front-left", new Transform3d(
                    new Translation3d(0.30, 0.25, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(30))), 0),
            new LocalizationCamera(1, "front-right", new Transform3d(
                    new Translation3d(0.30, -0.25, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(-30))), 0),
            new LocalizationCamera(2, "back", new Transform3d(
                    new Translation3d(-0.30, 0, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(180))), 0)
    };
    /**
     * The localizer starts once every camera has reported its calibration, or after this long with the cameras that have, so a camera that
     * never connects cannot keep it off.
     */
    static final double CAMERA_CALIBRATION_TIMEOUT_SECONDS = 10;
    /** How many times farther the robot really moves than its wheels report, as gtsamcalibrator measures it from turning in place. */
    static final double ODOMETRY_SCALE = 1;
    /** How well a pose reset knows the robot's pose: the robot placed at its starting pose by hand. */
    static final PoseStandardDeviations RESET_STANDARD_DEVIATIONS = new PoseStandardDeviations(0.05, 0.05, 0.01, 0.01, 0.01, Math.toRadians(2));
    /**
     * The odometry noise formula and its collision and gyro jump thresholds. Most teams can keep the library's values; gtsamcalibrator's
     * --fit-noise fits them to a robot from its logs.
     */
    static final OdometryStepConfig ODOMETRY_STEP_CONFIG = new OdometryStepConfig();
    /** How much odometry the pose provider keeps, to bring a result forward to now. */
    static final double POSE_HISTORY_SECONDS = 1.0;
    /**
     * Whether the localizer learns the field's tag poses as it drives, for practice on a field whose tags may be off the layout. In matches,
     * keep it false and load the layout learned in practice.
     */
    static final boolean SHOULD_LEARN_FIELD = false;
    /**
     * Whether the localizer learns the cameras' mounts and time offsets as it drives, from the configured ones. gtsamcalibrator, from a
     * log, is the better tool for them; this is for checking a mount after a hit, say. Copy the learned values from the saved calibration
     * into {@link #CAMERAS} and turn it off again.
     */
    static final boolean SHOULD_LEARN_CAMERA_MOUNTS = false;
    /**
     * Whether a coprocessor that runs the gtsamlocalizer-coprocessor program solves instead of the robot, so the robot's CPU does none of
     * the solving. To simulate with it, run the program on the computer too: gtsamlocalizer-coprocessor --server 127.0.0.1.
     */
    static final boolean SHOULD_USE_COPROCESSOR = false;
    /** Where the dashboard's save button writes the learned tags. */
    static final Path SAVED_LAYOUT_PATH = Filesystem.getOperatingDirectory().toPath().resolve("gtsam").resolve("learned-layout.json");
    /** Where the dashboard's save button writes every estimated quantity, as JSON. */
    static final Path SAVED_CALIBRATION_PATH = Filesystem.getOperatingDirectory().toPath().resolve("gtsam").resolve("calibration.json");
    /** How many times a localizer that faulted is started again. */
    static final int MAXIMUM_RESTARTS = 2;

    private static AprilTagFieldLayout loadFieldLayout() {
        if (Files.exists(LEARNED_LAYOUT_PATH)) {
            try {
                return new AprilTagFieldLayout(LEARNED_LAYOUT_PATH);
            } catch (IOException exception) {
                DriverStation.reportWarning("The learned layout cannot be read, so the official one is used: " + exception, false);
            }
        }
        return AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    }
}
