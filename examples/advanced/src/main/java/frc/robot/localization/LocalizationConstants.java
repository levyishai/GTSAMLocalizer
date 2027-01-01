package frc.robot.localization;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;

/**
 * What a team sets, in the groups of the documentation's configuration page. Everything else keeps the library's defaults, which are not
 * listed here on purpose. The modules' locations come from TunerConstants.
 */
public class LocalizationConstants {
    // ---- Your robot: set these first ----

    /**
     * The cameras: each one's name in PhotonVision, its pose on the robot (x forward, y left, z up, from the robot's center on the floor)
     * and its time offset in seconds. PhotonVision gives the lens calibrations by itself. The poses from CAD are a start, and the time
     * offsets can stay 0, until gtsamcalibrator measures both.
     */
    public static final LocalizationCamera[] CAMERAS = {
            new LocalizationCamera(0, "front-left", new Transform3d(
                    new Translation3d(0.30, 0.25, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(30))), 0),
            new LocalizationCamera(1, "front-right", new Transform3d(
                    new Translation3d(0.30, -0.25, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(-30))), 0),
            new LocalizationCamera(2, "back", new Transform3d(
                    new Translation3d(-0.30, 0, 0.35), new Rotation3d(0, Math.toRadians(-20), Math.toRadians(180))), 0)
    };

    // ---- Measured values: gtsamcalibrator finds these, and the cameras' poses and time offsets above, from a log ----

    /** How many times farther the robot really moves than its wheels report. */
    static final double ODOMETRY_SCALE = 1;

    // ---- Options: off unless you need them ----

    /**
     * Whether the localizer learns the field's tag poses as it drives, for practice on a field whose tags may be off the layout. In matches,
     * keep it false and load the layout learned in practice (see {@link FieldLayoutLoader}).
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

    /** The field: the official layout, or a learned one from the deploy folder. */
    public static final AprilTagFieldLayout FIELD_LAYOUT = FieldLayoutLoader.load();
}
