// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearAcceleration;
import frc.robot.generated.TunerConstants;
import java.util.Queue;

/** IO implementation for Pigeon 2. */
public class GyroIOPigeon2 implements GyroIO {
  private final Pigeon2 pigeon =
      new Pigeon2(TunerConstants.DrivetrainConstants.Pigeon2Id, TunerConstants.kCANBus);
  private final StatusSignal<Angle> yaw = pigeon.getYaw();
  private final Queue<Double> yawPositionQueue;
  private final Queue<Double> yawTimestampQueue;
  private final StatusSignal<AngularVelocity> yawVelocity = pigeon.getAngularVelocityZWorld();

  // For GTSAMLocalizer: the pitch, roll and acceleration, sampled with the yaw
  private final StatusSignal<Angle> pitch = pigeon.getPitch();
  private final StatusSignal<Angle> roll = pigeon.getRoll();
  private final StatusSignal<LinearAcceleration> accelerationX = pigeon.getAccelerationX();
  private final StatusSignal<LinearAcceleration> accelerationY = pigeon.getAccelerationY();
  private final Queue<Double> pitchQueue;
  private final Queue<Double> rollQueue;
  private final Queue<Double> accelerationXQueue;
  private final Queue<Double> accelerationYQueue;

  public GyroIOPigeon2() {
    if (TunerConstants.DrivetrainConstants.Pigeon2Configs != null) {
      pigeon.getConfigurator().apply(TunerConstants.DrivetrainConstants.Pigeon2Configs);
    } else {
      pigeon.getConfigurator().apply(new Pigeon2Configuration());
    }

    pigeon.getConfigurator().setYaw(0.0);
    yaw.setUpdateFrequency(Drive.ODOMETRY_FREQUENCY);
    yawVelocity.setUpdateFrequency(50.0);
    BaseStatusSignal.setUpdateFrequencyForAll(
        Drive.ODOMETRY_FREQUENCY, pitch, roll, accelerationX, accelerationY);
    pigeon.optimizeBusUtilization();
    yawTimestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
    yawPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(yaw.clone());
    pitchQueue = PhoenixOdometryThread.getInstance().registerSignal(pitch.clone());
    rollQueue = PhoenixOdometryThread.getInstance().registerSignal(roll.clone());
    accelerationXQueue = PhoenixOdometryThread.getInstance().registerSignal(accelerationX.clone());
    accelerationYQueue = PhoenixOdometryThread.getInstance().registerSignal(accelerationY.clone());
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(yaw, yawVelocity).equals(StatusCode.OK);
    inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
    inputs.yawVelocityRadPerSec = Units.degreesToRadians(yawVelocity.getValueAsDouble());

    inputs.odometryYawTimestamps =
        yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryYawPositions =
        yawPositionQueue.stream()
            .map((Double value) -> Rotation2d.fromDegrees(value))
            .toArray(Rotation2d[]::new);
    yawTimestampQueue.clear();
    yawPositionQueue.clear();

    // For GTSAMLocalizer: every queue gets one value per odometry sample, so the arrays line up
    // with the yaw's. The acceleration is in g, Phoenix's unit for it.
    inputs.odometryPitchDegrees =
        pitchQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryRollDegrees = rollQueue.stream().mapToDouble((Double value) -> value).toArray();
    final double[] accelerationsX =
        accelerationXQueue.stream().mapToDouble((Double value) -> value).toArray();
    final double[] accelerationsY =
        accelerationYQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryHorizontalAccelerationsG = new double[accelerationsX.length];
    for (int i = 0; i < accelerationsX.length; i++) {
      inputs.odometryHorizontalAccelerationsG[i] = Math.hypot(accelerationsX[i], accelerationsY[i]);
    }
    pitchQueue.clear();
    rollQueue.clear();
    accelerationXQueue.clear();
    accelerationYQueue.clear();
  }
}
