package frc.robot.subsystems.localizer;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import frc.robot.subsystems.localizer.LocalizerIO.LocalizerIOInputs;
import frc.robot.subsystems.vision.VisionConstants;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Runs the replay IO, solving again with the native library. */
class LocalizerIOReplayTest {
  /**
   * The robot code starts the localizer again when a camera connects late and after a fault. The
   * batch file then goes on, with the new start after the batches it already has.
   */
  @Test
  void aRestartKeepsTheBatchFile(@TempDir Path directory) throws IOException {
    final Path batchFilePath = directory.resolve("replay.batches");
    final GTSAMLocalizerConfig config =
        GTSAMLocalizerConfig.createFromLayout(VisionConstants.aprilTagLayout);
    final LocalizerIOReplay io = new LocalizerIOReplay(true, batchFilePath);
    io.updateInputs(new LocalizerIOInputs());
    io.start(config);
    io.submit(new GTSAMCycleBatch(0, 1.00));
    final int startSize = (int) Files.size(batchFilePath);
    io.submit(new GTSAMCycleBatch(1, 1.02));
    final byte[] beforeRestart = Files.readAllBytes(batchFilePath);

    io.start(config);
    io.submit(new GTSAMCycleBatch(2, 1.04));

    final byte[] afterRestart = Files.readAllBytes(batchFilePath);
    assertTrue(afterRestart.length > beforeRestart.length);
    assertArrayEquals(beforeRestart, Arrays.copyOf(afterRestart, beforeRestart.length));
    // The restart writes the config, the map and its batch, as the start did after the file's header
    assertTrue(afterRestart.length - beforeRestart.length > startSize / 2);
  }
}
