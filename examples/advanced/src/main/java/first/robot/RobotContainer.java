package first.robot;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.generated.TunerConstants;
import first.robot.localization.Localization;
import first.robot.simulation.VisionSimulation;
import first.robot.subsystems.Drivetrain;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class RobotContainer {
    /**
     * Where the autonomous routine starts, on the blue alliance's side of the field. Set it to your routine's starting pose, for the alliance
     * the robot is on. A pose is measured from the field's center, x toward the blue alliance's wall, so this one faces the red alliance.
     */
    private static final Pose2d AUTONOMOUS_START_POSE = new Pose2d(6.1, 0, Rotation2d.PI);
    private static final double MAXIMUM_SPEED_METERS_PER_SECOND = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private static final double MAXIMUM_ANGULAR_SPEED_RADIANS_PER_SECOND = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    private final CommandXboxController controller = new CommandXboxController(0);
    private final Drivetrain drivetrain = TunerConstants.createDrivetrain();
    private final Localization localization = new Localization(drivetrain);
    private final VisionSimulation visionSimulation = RobotBase.isSimulation() ? new VisionSimulation(drivetrain) : null;
    private final SwerveRequest.FieldCentric fieldCentricDrive = new SwerveRequest.FieldCentric()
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
