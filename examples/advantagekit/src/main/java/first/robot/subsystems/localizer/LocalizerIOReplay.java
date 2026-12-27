package first.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.runner.GTSAMInlineRunner;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import java.nio.file.Path;
import org.littletonrobotics.junction.Logger;

/**
 * GTSAMLocalizer's IO in a replay. The logged status drives the robot code exactly as it ran. When
 * re-solving, it also solves the batches the replay rebuilds from the logged inputs, one per cycle,
 * on the replay's own thread, and logs those results as outputs under "Localizer/Resolved", to try
 * new settings on a real log. The robot code keeps using the logged results either way.
 */
public class LocalizerIOReplay implements LocalizerIO {
  private final boolean shouldResolve;
  private final Path batchFilePath;
  private GTSAMInlineRunner runner = null;
  private GTSAMLocalizerConfig config = null;
  private LocalizerIOInputs loggedInputs = null;

  /**
   * @param shouldResolve whether to solve the batches again, next to the logged results
   * @param batchFilePath where to write the batches for gtsamcalibrator while re-solving, or null
   */
  public LocalizerIOReplay(boolean shouldResolve, Path batchFilePath) {
    this.shouldResolve = shouldResolve;
    this.batchFilePath = batchFilePath;
  }

  @Override
  public void start(GTSAMLocalizerConfig config) {
    this.config = config;
    if (runner != null) {
      runner.close();
      runner = null;
    }
  }

  @Override
  public void submit(GTSAMCycleBatch batch) {
    if (!shouldResolve || config == null || loggedInputs == null) {
      return;
    }
    if (runner == null) {
      runner = new GTSAMInlineRunner();
      // The map the robot ran with, from the log.
      runner.start(config, loggedInputs.mapText);
      if (batchFilePath != null) {
        runner.startWritingBatches(batchFilePath);
      }
    }
    runner.submit(batch);
    logResult(runner.getStatus());
  }

  @Override
  public void updateInputs(LocalizerIOInputs inputs) {
    // Nothing to read: AdvantageKit fills the inputs from the log right after this call.
    loggedInputs = inputs;
  }

  private void logResult(RunnerStatus status) {
    final GTSAMLocalizerResult result = status.latestResult();
    Logger.recordOutput("Localizer/Resolved/FaultCode", status.faultCode().name());
    if (result == null) {
      return;
    }
    Logger.recordOutput("Localizer/Resolved/Health", result.health().name());
    if (result.hasPose()) {
      Logger.recordOutput("Localizer/Resolved/Pose", result.fieldToRobot().toPose2d());
    }
  }
}
