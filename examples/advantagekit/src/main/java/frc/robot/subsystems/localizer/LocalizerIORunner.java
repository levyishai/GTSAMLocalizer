package frc.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.runner.GTSAMLocalizerRunner;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import edu.wpi.first.wpilibj.DriverStation;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.CompletableFuture;

/**
 * GTSAMLocalizer's IO over one of the library's runners, which solves outside the robot loop. The
 * IOs that solve differ only in their runner, so they log the same inputs, and a replay reads a log
 * of either the same way. The files are read and written here, so a replay touches none.
 */
public abstract class LocalizerIORunner implements LocalizerIO, AutoCloseable {
  private final GTSAMLocalizerRunner runner;
  private final Path mapPath;
  private final Path savedMapPath;
  private final Path savedCalibrationPath;
  private String mapText = "";
  private boolean isStarted = false;

  /**
   * @param runner the runner that solves
   * @param mapPath the saved map to start from, if the file exists
   * @param savedMapPath where to save the learned map
   * @param savedCalibrationPath where to save every estimated quantity, as JSON
   */
  protected LocalizerIORunner(
      GTSAMLocalizerRunner runner, Path mapPath, Path savedMapPath, Path savedCalibrationPath) {
    this.runner = runner;
    this.mapPath = mapPath;
    this.savedMapPath = savedMapPath;
    this.savedCalibrationPath = savedCalibrationPath;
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
  public void saveMap() {
    save(runner.exportMap(), savedMapPath);
  }

  @Override
  public void saveCalibration() {
    save(runner.exportCalibrationJson(), savedCalibrationPath);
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

  /** Stops the runner. */
  @Override
  public void close() {
    runner.close();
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

  /**
   * Writes an export to a file once the runner has it, which is after every batch submitted so far
   * is solved. The runner never waits for it on the robot loop. An empty export (no localizer is
   * running, or the export failed) writes nothing.
   */
  private static void save(CompletableFuture<String> export, Path path) {
    export.thenAccept(
        text -> {
          if (text.isEmpty()) {
            return;
          }
          try {
            Files.createDirectories(path.getParent());
            Files.writeString(path, text);
          } catch (IOException exception) {
            DriverStation.reportWarning(path + " cannot be saved: " + exception, false);
          }
        });
  }
}
