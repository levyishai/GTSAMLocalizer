package frc.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import org.littletonrobotics.junction.AutoLog;

/**
 * GTSAMLocalizer's IO. The real IO solves on a thread of its own and the coprocessor IO on a
 * coprocessor, so which result is finished in a given cycle depends on timing: that is why the
 * runner's status, with the newest result's bytes, is a logged input. In a replay, the logged
 * status is read back instead.
 */
public interface LocalizerIO {
  @AutoLog
  public static class LocalizerIOInputs {
    public boolean isStarted = false;
    /** The newest result, encoded; WireFormat.decodeResult reads it. */
    public byte[] latestResultMessage = new byte[0];

    public boolean isStalled = false;
    public boolean isOverloaded = false;
    public int queueDepth = 0;
    public double meanSolveTimeSeconds = 0;
    public double p99SolveTimeSeconds = 0;
    public double maximumSolveTimeSeconds = 0;
    public long droppedVisionCycleCount = 0;
    public long droppedBatchCount = 0;
    public String faultCode = "NONE";
    public String faultMessage = "";
    public String batchFileError = "";
    /** The map the localizer started from. */
    public String mapText = "";
  }

  /** Starts the localizer, replacing a running one. */
  public default void start(GTSAMLocalizerConfig config) {}

  /** Hands over one cycle's batch. */
  public default void submit(GTSAMCycleBatch batch) {}

  /**
   * Saves what the localizer has learned as a map file, once every batch handed over so far is
   * solved. Nothing reads the file back in the same run, so a replay, which saves nothing, runs the
   * same.
   */
  public default void saveMap() {}

  /**
   * Saves every estimated quantity's start value, estimate and standard deviations, such as the
   * learned camera mounts, as JSON, to review before copying the values into the constants.
   */
  public default void saveCalibration() {}

  public default void updateInputs(LocalizerIOInputs inputs) {}
}
