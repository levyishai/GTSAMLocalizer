package frc.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import java.nio.file.Path;

/** Runs GTSAMLocalizer on a thread of its own, so the robot loop never waits for a solve. */
public class LocalizerIOReal extends LocalizerIORunner {
  /**
   * @param savedLayoutPath where to save the learned tags, as a WPILib field layout
   * @param savedCalibrationPath where to save every estimated quantity, as JSON
   */
  public LocalizerIOReal(Path savedLayoutPath, Path savedCalibrationPath) {
    super(new GTSAMAsyncRunner(), savedLayoutPath, savedCalibrationPath);
  }
}
