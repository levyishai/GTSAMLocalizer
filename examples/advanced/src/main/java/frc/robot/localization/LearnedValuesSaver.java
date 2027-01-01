package frc.robot.localization;

import com.levyishai.gtsamlocalizer.runner.GTSAMLocalizerRunner;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.CompletableFuture;

/**
 * Two dashboard buttons that save what the localizer learned while driving, to files in the robot's operating directory.
 */
class LearnedValuesSaver {
    private static final Path SAVE_DIRECTORY = Filesystem.getOperatingDirectory().toPath().resolve("gtsam");
    /** The learned tags. */
    private static final Path SAVED_LAYOUT_PATH = SAVE_DIRECTORY.resolve("learned-layout.json");
    /** Every estimated quantity, as JSON. */
    private static final Path SAVED_CALIBRATION_PATH = SAVE_DIRECTORY.resolve("calibration.json");

    private final GTSAMLocalizerRunner runner;

    LearnedValuesSaver(GTSAMLocalizerRunner runner) {
        this.runner = runner;
        SmartDashboard.putData("Localization/Save Layout", Commands.runOnce(this::saveLayout).ignoringDisable(true));
        SmartDashboard.putData("Localization/Save Calibration", Commands.runOnce(this::saveCalibration).ignoringDisable(true));
    }

    /**
     * Saves the learned tags as a WPILib field layout. Copy the file to src/main/deploy/gtsam/layout.json in the project, where
     * {@link FieldLayoutLoader} finds it, and give it to PhotonVision too, so everything uses the same tags.
     */
    private void saveLayout() {
        save(runner.exportLayoutJson(), SAVED_LAYOUT_PATH);
    }

    /**
     * Saves every estimated quantity's start value, estimate and standard deviations, such as the learned camera mounts, to review before
     * copying the values into the constants.
     */
    private void saveCalibration() {
        save(runner.exportCalibrationJson(), SAVED_CALIBRATION_PATH);
    }

    /**
     * Writes a text once the runner has it, which is after every batch submitted so far is solved. An empty one means no localizer runs.
     */
    private static void save(CompletableFuture<String> text, Path path) {
        text.thenAccept(content -> {
            if (!content.isEmpty())
                write(content, path);
        });
    }

    private static void write(String content, Path path) {
        try {
            Files.createDirectories(path.getParent());
            Files.writeString(path, content);
        } catch (IOException exception) {
            DriverStation.reportWarning(path + " cannot be saved: " + exception, false);
        }
    }
}
