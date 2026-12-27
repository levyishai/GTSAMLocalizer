package first.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import org.littletonrobotics.junction.AutoLog;

/**
 * GTSAMLocalizer's IO. The real IO solves on a thread of its own and the coprocessor IO on a
 * coprocessor, so which result is finished in a given cycle depends on timing: that is why the
 * runner's status, with the newest result inside, is a logged input. The status is a WPILib
 * protobuf type, so it is one field, and a replay reads the same status back.
 */
public interface LocalizerIO {
  @AutoLog
  public static class LocalizerIOInputs {
    /** The runner's status, with the newest result. A protobuf input needs a value to start as. */
    public RunnerStatus status = RunnerStatus.EMPTY;

    /** The map the localizer started from. */
    public String mapText = "";

    /**
     * What the running localizer warned about since it started: a map file or text that cannot be
     * read, and settings that work against each other.
     */
    public String[] warnings = new String[0];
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
