package frc.robot.subsystems.localizer;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.runner.FallbackDecision;
import com.levyishai.gtsamlocalizer.runner.FaultCode;
import com.levyishai.gtsamlocalizer.runner.GTSAMFallbackPolicy;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.subsystems.localizer.LocalizerIO.LocalizerIOInputs;
import frc.robot.subsystems.vision.VisionConstants;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Runs the coprocessor IO with no coprocessor program, on a NetworkTables instance of its own: what
 * a robot sees while its coprocessor is off.
 */
class LocalizerIOCoprocessorTest {
  private static final String MAP_TEXT = "a saved map";

  /**
   * The IO logs the map it started from and the waiting batches, reports a stall once a batch has
   * waited longer than the runner's limit, which makes the fallback policy use the drive's own
   * estimator, and saves no map file from an export that was never answered.
   */
  @Test
  void aMissingCoprocessorShowsAsAStall(@TempDir Path directory)
      throws IOException, InterruptedException {
    final Path mapPath = directory.resolve("map.txt");
    final Path savedMapPath = directory.resolve("saved").resolve("learned-map.txt");
    final Path savedCalibrationPath = directory.resolve("saved").resolve("calibration.json");
    Files.writeString(mapPath, MAP_TEXT);
    final NetworkTableInstance instance = NetworkTableInstance.create();
    try (LocalizerIOCoprocessor io =
        new LocalizerIOCoprocessor(instance, mapPath, savedMapPath, savedCalibrationPath)) {
      final LocalizerIOInputs inputs = new LocalizerIOInputs();
      io.updateInputs(inputs);
      assertFalse(inputs.isStarted);
      assertEquals("", inputs.mapText);

      io.start(GTSAMLocalizerConfig.createFromLayout(VisionConstants.aprilTagLayout));
      io.submit(new GTSAMCycleBatch(0, 1.0));
      io.updateInputs(inputs);
      assertTrue(inputs.isStarted);
      assertEquals(MAP_TEXT, inputs.mapText);
      assertEquals(1, inputs.queueDepth);
      assertFalse(inputs.isStalled);
      assertEquals(FaultCode.NONE.name(), inputs.faultCode);
      assertEquals(0, inputs.latestResultMessage.length);

      // The export's answer never comes, so after the runner's two seconds it is the empty one.
      io.saveMap();
      io.saveCalibration();
      Thread.sleep(2500);
      io.updateInputs(inputs);
      assertTrue(inputs.isStalled, "a batch has waited longer than the stall limit");
      assertEquals(FaultCode.NONE.name(), inputs.faultCode);
      assertFalse(Files.exists(savedMapPath));
      assertFalse(Files.exists(savedCalibrationPath));

      final FallbackDecision decision =
          new GTSAMFallbackPolicy().update(true, createRunnerStatus(inputs));
      assertFalse(decision.isUsingLocalizer());
      assertFalse(decision.shouldRestart());
    } finally {
      instance.close();
    }
  }

  /** The status as the localizer rebuilds it from the logged inputs. */
  private static RunnerStatus createRunnerStatus(LocalizerIOInputs inputs) {
    return new RunnerStatus(
        null,
        inputs.latestResultMessage,
        inputs.isStalled,
        inputs.isOverloaded,
        inputs.queueDepth,
        inputs.meanSolveTimeSeconds,
        inputs.p99SolveTimeSeconds,
        inputs.maximumSolveTimeSeconds,
        inputs.droppedVisionCycleCount,
        inputs.droppedBatchCount,
        FaultCode.valueOf(inputs.faultCode),
        inputs.faultMessage,
        inputs.batchFileError);
  }
}
