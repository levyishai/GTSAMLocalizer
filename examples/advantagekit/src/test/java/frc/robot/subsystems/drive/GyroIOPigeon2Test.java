package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import frc.robot.subsystems.drive.GyroIO.GyroIOInputs;
import org.junit.jupiter.api.Test;

/** Runs the Pigeon's IO on Phoenix's simulated device, with the odometry thread sampling it. */
class GyroIOPigeon2Test {
  /**
   * The odometry thread samples the pitch, roll and acceleration with the yaw, so every odometry
   * sample has one value of each.
   */
  @Test
  void theQualitySignalsAreSampledWithTheYaw() throws InterruptedException {
    assertTrue(HAL.initialize(500, 0));
    final GyroIOPigeon2 io = new GyroIOPigeon2();
    PhoenixOdometryThread.getInstance().start();
    final GyroIOInputs inputs = new GyroIOInputs();
    int sampleCount = 0;
    for (int cycle = 0; cycle < 10; cycle++) {
      Thread.sleep(20);
      Drive.odometryLock.lock();
      try {
        io.updateInputs(inputs);
      } finally {
        Drive.odometryLock.unlock();
      }
      sampleCount += inputs.odometryYawTimestamps.length;
      assertEquals(inputs.odometryYawTimestamps.length, inputs.odometryYawPositions.length);
      assertEquals(inputs.odometryYawTimestamps.length, inputs.odometryPitchDegrees.length);
      assertEquals(inputs.odometryYawTimestamps.length, inputs.odometryRollDegrees.length);
      assertEquals(
          inputs.odometryYawTimestamps.length, inputs.odometryHorizontalAccelerationsG.length);
      for (double acceleration : inputs.odometryHorizontalAccelerationsG) {
        assertTrue(Double.isFinite(acceleration) && acceleration >= 0);
      }
    }
    assertTrue(sampleCount > 0, "the odometry thread must have sampled the gyro");
  }
}
