package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.levyishai.gtsamlocalizer.result.Health;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.generated.TunerConstants;
import frc.robot.simulation.VisionSimulation;
import frc.robot.subsystems.Drivetrain;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * Runs the localizer on the simulated robot, in real time, as the robot program would.
 */
class LocalizationSimulationTest {
    private static final long LOOP_PERIOD_MILLISECONDS = 20;
    private static final Pose2d START_POSE = new Pose2d(2.2, 4.0, Rotation2d.kZero);

    @BeforeAll
    static void startSimulation() {
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    /**
     * The robot starts in front of the hub's tags with no pose reset for the localizer, and drives 2 m sideways and back while its wheels
     * read 2% short. The localizer must find the robot from the cameras' pose solves, and then follow it to a few centimeters, though the
     * wheels alone end 8 cm off.
     */
    @Test
    void theLocalizerFindsAndFollowsTheSimulatedRobot() throws InterruptedException {
        try (Drivetrain drivetrain = TunerConstants.createDrivetrain()) {
            drivetrain.resetPose(START_POSE);
            final VisionSimulation simulation = new VisionSimulation(drivetrain);
            simulation.resetTruePose(START_POSE);
            final Localization localization = new Localization(drivetrain);
            final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric();
            double secondsUntilFound = Double.NaN;

            for (int loop = 0; loop < 400; loop++) {
                final double timeSeconds = loop * LOOP_PERIOD_MILLISECONDS / 1000.0;
                drivetrain.setControl(drive.withVelocityY(timeSeconds < 4 ? 0.5 : -0.5));
                simulation.update();
                localization.update();
                if (Double.isNaN(secondsUntilFound) && localization.getLocalizerPose().isPresent())
                    secondsUntilFound = timeSeconds;
                Thread.sleep(LOOP_PERIOD_MILLISECONDS);
            }
            drivetrain.setControl(new SwerveRequest.Idle());

            final Pose2d truePose = simulation.getTruePose();
            final double localizerErrorMeters = localization.getLocalizerPose().orElseThrow().getTranslation().getDistance(truePose.getTranslation());
            System.out.printf("found after %.2f s; at the end, localizer %.3f m from the true pose%n", secondsUntilFound, localizerErrorMeters);
            assertTrue(secondsUntilFound < 3, "the localizer must find the robot from the pose solves");
            assertEquals(Health.OK, localization.getHealth());
            assertTrue(localizerErrorMeters < 0.05, "the localizer must follow the robot");
        }
    }
}
