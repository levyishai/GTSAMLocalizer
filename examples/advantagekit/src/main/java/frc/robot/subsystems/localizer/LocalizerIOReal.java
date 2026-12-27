package frc.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import edu.wpi.first.wpilibj.DriverStation;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

/** Runs GTSAMLocalizer on a thread of its own, so the robot loop never waits for a solve. */
public class LocalizerIOReal implements LocalizerIO {
  private final GTSAMAsyncRunner runner = new GTSAMAsyncRunner();
  private final Path mapPath;
  private String mapText = "";
  private boolean isStarted = false;

  /**
   * @param mapPath the saved map to start from, if the file exists
   */
  public LocalizerIOReal(Path mapPath) {
    this.mapPath = mapPath;
  }

  @Override
  public void start(GTSAMLocalizerConfig config) {
    mapText = readMap();
    runner.start(config, mapText);
    isStarted = true;
  }

  @Override
  public void submit(GTSAMCycleBatch batch) {
    runner.submit(batch);
  }

  @Override
  public void updateInputs(LocalizerIOInputs inputs) {
    final RunnerStatus status = runner.getStatus();
    inputs.isStarted = isStarted;
    inputs.latestResultMessage =
        status.latestResultMessage() == null ? new byte[0] : status.latestResultMessage();
    inputs.isStalled = status.isStalled();
    inputs.isOverloaded = status.isOverloaded();
    inputs.queueDepth = status.queueDepth();
    inputs.meanSolveTimeSeconds = status.meanSolveTimeSeconds();
    inputs.p99SolveTimeSeconds = status.p99SolveTimeSeconds();
    inputs.maximumSolveTimeSeconds = status.maximumSolveTimeSeconds();
    inputs.droppedVisionCycleCount = status.droppedVisionCycleCount();
    inputs.droppedBatchCount = status.droppedBatchCount();
    inputs.faultCode = status.faultCode().name();
    inputs.faultMessage = status.faultMessage();
    inputs.batchFileError = status.batchFileError();
    inputs.mapText = mapText;
  }

  private String readMap() {
    if (!Files.exists(mapPath)) {
      return "";
    }
    try {
      return Files.readString(mapPath);
    } catch (IOException exception) {
      DriverStation.reportWarning(
          "The map " + mapPath + " cannot be read, so the field layout is used: " + exception,
          false);
      return "";
    }
  }
}
