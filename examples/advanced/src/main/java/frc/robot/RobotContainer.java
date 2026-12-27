package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.generated.TunerConstants;
import frc.robot.localization.Localization;
import frc.robot.simulation.VisionSimulation;
import frc.robot.subsystems.Drivetrain;

public class RobotContainer {
    /**
     * Where the autonomous routine starts, on the blue alliance's side of the field. Set it to your routine's starting pose, for the alliance
     * the robot is on.
     */
    private static final Pose2d AUTONOMOUS_START_POSE = new Pose2d(2.2, 4.0, Rotation2d.kZero);
    private static final double MAXIMUM_SPEED_METERS_PER_SECOND = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private static final double MAXIMUM_ANGULAR_SPEED_RADIANS_PER_SECOND = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    private final CommandXboxController controller = new CommandXboxController(0);
    private final Drivetrain drivetrain = TunerConstants.createDrivetrain();
    private final Localization localization = new Localization(drivetrain);
    private final VisionSimulation visionSimulation = RobotBase.isSimulation() ? new VisionSimulation(drivetrain) : null;
    private final SwerveRequest.FieldCentric fieldCentricDrive = new SwerveRequest.FieldCentric()
            .withDeadband(MAXIMUM_SPEED_METERS_PER_SECOND * 0.1)
            .withRotationalDeadband(MAXIMUM_ANGULAR_SPEED_RADIANS_PER_SECOND * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    public RobotContainer() {
        drivetrain.setDefaultCommand(drivetrain.applyRequest(() -> fieldCentricDrive
                .withVelocityX(-controller.getLeftY() * MAXIMUM_SPEED_METERS_PER_SECOND)
                .withVelocityY(-controller.getLeftX() * MAXIMUM_SPEED_METERS_PER_SECOND)
                .withRotationalRate(-controller.getRightX() * MAXIMUM_ANGULAR_SPEED_RADIANS_PER_SECOND)));
        // In simulation the robot starts where autonomous does, so it begins in front of tags.
        if (RobotBase.isSimulation())
            resetPoseForAutonomous();
    }

    /**
     * Runs the localizer's loop. Call it once per robot loop, after the command scheduler.
     */
    public void updateLocalization() {
        localization.update();
    }

    /**
     * Runs the cameras' simulation. Call it once per simulation loop.
     */
    public void updateSimulation() {
        visionSimulation.update();
    }

    /**
     * Tells the drivetrain and the localizer where the robot starts autonomous. In simulation, it also places the simulated robot there.
     */
    public void resetPoseForAutonomous() {
        drivetrain.resetPose(AUTONOMOUS_START_POSE);
        localization.resetPose(AUTONOMOUS_START_POSE);
        if (visionSimulation != null)
            visionSimulation.resetTruePose(AUTONOMOUS_START_POSE);
    }
}
