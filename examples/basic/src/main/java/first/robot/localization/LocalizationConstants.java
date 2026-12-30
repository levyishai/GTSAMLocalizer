package first.robot.localization;

import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

public class LocalizationConstants {
    static final Field FIELD = Field.loadField(Fields.DEFAULT_FIELD);
    /**
     * The cameras: each one's name in PhotonVision, and its pose on the robot (x forward, y left, z up, from the robot's center on the
     * floor). Set them to your robot's; gtsamcalibrator measures the mounts from a log.
     */
    static final LocalizationCamera[] CAMERAS = {
            new LocalizationCamera(0, "front-left", new Transform3d(
                    new Translation3d(0.30, 0.25, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(30)))),
            new LocalizationCamera(1, "front-right", new Transform3d(
                    new Translation3d(0.30, -0.25, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(-30))))
    };
    /**
     * The localizer starts once every camera has reported its calibration, or after this long with the cameras that have, so a camera that
     * never connects cannot keep it off.
     */
    static final double CAMERA_CALIBRATION_TIMEOUT_SECONDS = 10;
    /** How well a pose reset knows the robot's pose: the robot placed at its starting pose by hand. */
    static final PoseStandardDeviations RESET_STANDARD_DEVIATIONS = new PoseStandardDeviations(0.05, 0.05, 0.01, 0.01, 0.01, Math.toRadians(2));
}
