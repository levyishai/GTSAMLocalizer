package frc.robot.localization;

import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;

public class LocalizationConstants {
    /** The field's tags. For a field learned with gtsamcalibrator, load its layout.json here: new AprilTagFieldLayout(path). */
    static final AprilTagFieldLayout FIELD_LAYOUT = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    /**
     * The cameras: each one's name in PhotonVision, its pose on the robot (x forward, y left, z up, from the robot's center on the floor)
     * and its time offset in seconds. Set them to your robot's; gtsamcalibrator measures the poses and the time offsets from a log.
     */
    static final LocalizationCamera[] CAMERAS = {
            new LocalizationCamera(0, "front-left", new Transform3d(
                    new Translation3d(0.30, 0.25, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(30))), 0),
            new LocalizationCamera(1, "front-right", new Transform3d(
                    new Translation3d(0.30, -0.25, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(-30))), 0)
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
}
