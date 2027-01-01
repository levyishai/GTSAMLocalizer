package frc.robot.localization;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

/**
 * Loads the field's tags: a learned layout when there is one in the deploy folder, and otherwise the official one.
 */
class FieldLayoutLoader {
    /** gtsamcalibrator's layout.json, or the one the dashboard's save button writes, copied to src/main/deploy/gtsam/layout.json. */
    private static final Path LEARNED_LAYOUT_PATH = Filesystem.getDeployDirectory().toPath().resolve("gtsam").resolve("layout.json");

    private FieldLayoutLoader() {
    }

    static AprilTagFieldLayout load() {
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
