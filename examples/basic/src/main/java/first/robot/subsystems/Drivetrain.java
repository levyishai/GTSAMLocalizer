package first.robot.subsystems;

import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.generated.TunerConstants.TunerSwerveDrivetrain;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;

import java.util.function.Supplier;

/**
 * The swerve drivetrain: CTRE's Phoenix 6 swerve, as a command-based subsystem. Projects from Tuner X's generator have a class like this
 * one, CommandSwerveDrivetrain; this one keeps only what the example uses.
 */
public class Drivetrain extends TunerSwerveDrivetrain implements Subsystem {
    private boolean hasAppliedForwardDirection = false;

    /**
     * @param drivetrainConstants the drivetrain's constants, from TunerConstants
     * @param modules             each module's constants, from TunerConstants
     */
    public Drivetrain(SwerveDrivetrainConstants<?> drivetrainConstants, SwerveModuleConstants<?, ?, ?>... modules) {
        super(drivetrainConstants, modules);
    }

    /**
     * @param request the request to apply, read every loop
     * @return a command that drives the drivetrain with the request
     */
    public Command applyRequest(Supplier<SwerveRequest> request) {
        return run(() -> setControl(request.get()));
    }

    /**
     * Field-centric driving is from the driver's point of view: forward is away from the alliance's wall. The alliance is known once the
     * driver station connects; it is applied while the robot is disabled, and once at first, so it never changes while the robot drives.
     */
    @Override
    public void periodic() {
        if (hasAppliedForwardDirection && !RobotState.isDisabled())
            return;
        MatchState.getAlliance().ifPresent(alliance -> {
            setOperatorForwardDirection(alliance);
            hasAppliedForwardDirection = true;
        });
    }
}
