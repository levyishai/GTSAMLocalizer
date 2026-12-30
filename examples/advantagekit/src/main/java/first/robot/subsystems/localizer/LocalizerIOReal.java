package first.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import java.nio.file.Path;

/** Runs GTSAMLocalizer on a thread of its own, so the robot loop never waits for a solve. */
public class LocalizerIOReal extends LocalizerIORunner {
  /**
   * @param mapPath the saved map to start from, if the file exists
   * @param savedMapPath where to save the learned map
   * @param savedCalibrationPath where to save every estimated quantity, as JSON
   */
  public LocalizerIOReal(Path mapPath, Path savedMapPath, Path savedCalibrationPath) {
    super(new GTSAMAsyncRunner(), mapPath, savedMapPath, savedCalibrationPath);
  }
}
