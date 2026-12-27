package frc.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.runner.GTSAMCoprocessorRunner;
import edu.wpi.first.networktables.NetworkTableInstance;
import java.nio.file.Path;

/**
 * Runs GTSAMLocalizer on a coprocessor that runs the gtsamlocalizer-coprocessor program: each
 * cycle's batch goes to it over NetworkTables, and its result comes back about one cycle later, so
 * the robot's CPU does none of the solving.
 *
 * <p>The batches are still built on the robot from the logged inputs, and the status this logs has
 * the same fields as {@link LocalizerIOReal}'s, so both replay modes read a log recorded with it
 * unchanged. Its solve times are round trips, from submitting a batch to reading its result. A
 * coprocessor that is off, late or restarted shows in the status as a stall or a fault, which the
 * fallback policy handles as with any runner.
 *
 * <p>The runner answers an export while the status is read, so a saved file is written on the robot
 * loop's thread, in the cycle its answer arrives.
 */
public class LocalizerIOCoprocessor extends LocalizerIORunner {
  /**
   * @param instance the robot's NetworkTables instance, normally NetworkTableInstance.getDefault()
   * @param mapPath the saved map to start from, if the file exists
   * @param savedMapPath where to save the learned map
   * @param savedCalibrationPath where to save every estimated quantity, as JSON
   */
  public LocalizerIOCoprocessor(
      NetworkTableInstance instance, Path mapPath, Path savedMapPath, Path savedCalibrationPath) {
    super(new GTSAMCoprocessorRunner(instance), mapPath, savedMapPath, savedCalibrationPath);
  }
}
