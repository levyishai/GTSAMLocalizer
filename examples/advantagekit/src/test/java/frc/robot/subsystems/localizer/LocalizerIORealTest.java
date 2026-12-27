package frc.robot.subsystems.localizer;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.runner.FaultCode;
import frc.robot.subsystems.localizer.LocalizerIO.LocalizerIOInputs;
import frc.robot.subsystems.vision.VisionConstants;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Runs the real IO, which solves on a thread of its own with the native library. */
class LocalizerIORealTest {
  private static final long TIMEOUT_MILLISECONDS = 10000;

  /**
   * A map file whose text the library cannot read does not stop the localizer: it starts from the
   * field layout, solves, and the inputs carry the warning that says so.
   */
  @Test
  void aMapThatCannotBeReadIsWarnedAbout(@TempDir Path directory)
      throws IOException, InterruptedException {
    final Path mapPath = directory.resolve("map.txt");
    Files.writeString(mapPath, "not a map");
    try (LocalizerIOReal io =
        new LocalizerIOReal(
            mapPath, directory.resolve("learned-map.txt"), directory.resolve("calibration.json"))) {
      final LocalizerIOInputs inputs = new LocalizerIOInputs();
      io.updateInputs(inputs);
      assertEquals(0, inputs.warnings.length);

      io.start(GTSAMLocalizerConfig.createFromLayout(VisionConstants.aprilTagLayout));
      io.submit(new GTSAMCycleBatch(0, 1.0));
      final long deadlineMilliseconds = System.currentTimeMillis() + TIMEOUT_MILLISECONDS;
      while ((inputs.warnings.length == 0 || inputs.status.latestResult() == null)
          && System.currentTimeMillis() < deadlineMilliseconds) {
        Thread.sleep(5);
        io.updateInputs(inputs);
      }

      assertEquals(1, inputs.warnings.length, String.join("; ", inputs.warnings));
      assertEquals("not a map", inputs.mapText);
      assertEquals(FaultCode.NONE, inputs.status.faultCode(), inputs.status.faultMessage());
      assertNotNull(inputs.status.latestResult());
      assertFalse(inputs.status.wasLatestBatchDropped());

      // The warnings are the running localizer's, so they do not repeat while it runs.
      io.updateInputs(inputs);
      assertEquals(1, inputs.warnings.length);
    }
  }
}
