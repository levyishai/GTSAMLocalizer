package frc.robot.subsystems;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;

import java.util.function.Supplier;

/**
 * The swerve drivetrain: CTRE's Phoenix 6 swerve, as a command-based subsystem, simulated on a computer. Projects from Tuner X's generator
 * have a class like this one, CommandSwerveDrivetrain; this one keeps only what the example uses.
 */
public class Drivetrain extends TunerSwerveDrivetrain implements Subsystem {
    private static final double SIMULATION_PERIOD_SECONDS = 0.004;

    private Notifier simulationNotifier = null;
    private double lastSimulationTimeSeconds = 0;
    private boolean hasAppliedOperatorPerspective = false;

    /**
     * @param drivetrainConstants the drivetrain's constants, from TunerConstants
     * @param modules             each module's constants, from TunerConstants
     */
    public Drivetrain(SwerveDrivetrainConstants drivetrainConstants, SwerveModuleConstants<?, ?, ?>... modules) {
        super(drivetrainConstants, modules);
        if (Utils.isSimulation())
            startSimulation();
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
        if (hasAppliedOperatorPerspective && !DriverStation.isDisabled())
            return;
        DriverStation.getAlliance().ifPresent(alliance -> {
            setOperatorPerspectiveForward(alliance == Alliance.Red ? Rotation2d.k180deg : Rotation2d.kZero);
            hasAppliedOperatorPerspective = true;
        });
    }

    @Override
    public void close() {
        if (simulationNotifier != null)
            simulationNotifier.close();
        super.close();
    }

    /**
     * Runs Phoenix's drivetrain simulation faster than the robot loop, so the simulated odometry is as smooth as a real one.
     */
    private void startSimulation() {
        lastSimulationTimeSeconds = Utils.getCurrentTimeSeconds();
        simulationNotifier = new Notifier(() -> {
            final double timeSeconds = Utils.getCurrentTimeSeconds();
            updateSimState(timeSeconds - lastSimulationTimeSeconds, RobotController.getBatteryVoltage());
            lastSimulationTimeSeconds = timeSeconds;
        });
        simulationNotifier.startPeriodic(SIMULATION_PERIOD_SECONDS);
    }
}
