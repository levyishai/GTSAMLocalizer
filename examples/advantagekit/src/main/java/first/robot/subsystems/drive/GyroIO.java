// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;
import org.wpilib.math.geometry.Rotation2d;

@GenerateBlank
public interface GyroIO {
  @AutoLog
  public static class GyroIOInputs {
    public boolean connected = false;
    public Rotation2d yawPosition = Rotation2d.ZERO;
    public double yawVelocityRadPerSec = 0.0;
    public double[] odometryYawTimestamps = new double[] {};
    public Rotation2d[] odometryYawPositions = new Rotation2d[] {};

    // For GTSAMLocalizer: the pitch, roll and horizontal acceleration at each odometry sample,
    // from which its odometry flags collisions and tipping. Empty when the gyro has none.
    public double[] odometryPitchDegrees = new double[] {};
    public double[] odometryRollDegrees = new double[] {};
    public double[] odometryHorizontalAccelerationsG = new double[] {};
  }

  public void updateInputs(GyroIOInputs inputs);
}
