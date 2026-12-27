package first.robot.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.levyishai.gtsamlocalizer.result.Health;
import first.robot.generated.TunerConstants;
import first.robot.simulation.VisionSimulation;
import first.robot.subsystems.Drivetrain;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.telemetry.DiscardTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

/**
 * Runs the localizer on the simulated robot, in real time, as the robot program would.
 */
class LocalizationSimulationTest {
    private static final long LOOP_PERIOD_MILLISECONDS = 20;
    private static final Pose2d START_POSE = new Pose2d(6.1, 0, Rotation2d.PI);
    private static final double DRIVING_SECONDS = 6, TOTAL_SECONDS = 7;
    private static final double SPEED_METERS_PER_SECOND = 0.5;

    @BeforeAll
    static void startSimulation() {
        assertTrue(HAL.initialize());
        // A robot program registers these itself; without any, every published value prints a warning.
        TelemetryRegistry.registerBackend("", new DiscardTelemetryBackend());
        TunableRegistry.registerBackend("", new MockTunableBackend());
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    /**
     * The robot starts in front of the hub's tags with no pose reset for the localizer, and drives 3 m sideways while its wheels read 2%
     * short, so the wheels alone end about 6 cm off. The localizer must find the robot from the cameras' pose solves, and end within 3 cm
     * of it.
     */
    @Test
    void theLocalizerFindsAndFollowsTheSimulatedRobot() throws InterruptedException {
        try (Drivetrain drivetrain = TunerConstants.createDrivetrain()) {
            drivetrain.resetPose(START_POSE);
            final VisionSimulation simulation = new VisionSimulation(drivetrain);
            simulation.resetTruePose(START_POSE);
            final Localization localization = new Localization(drivetrain);
            final SwerveDriveState startState = drivetrain.getState();
            final SwerveDriveOdometry wheelOdometry =
                    new SwerveDriveOdometry(drivetrain.getKinematics(), startState.RawHeading, startState.ModulePositions, START_POSE);
            final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric();
            double secondsUntilFound = Double.NaN;

            for (int loop = 0; loop < TOTAL_SECONDS * 1000 / LOOP_PERIOD_MILLISECONDS; loop++) {
                final double timeSeconds = loop * LOOP_PERIOD_MILLISECONDS / 1000.0;
                drivetrain.setControl(drive.withVelocityY(timeSeconds < DRIVING_SECONDS ? SPEED_METERS_PER_SECOND : 0));
                simulation.update();
                localization.update();
                final SwerveDriveState state = drivetrain.getState();
                wheelOdometry.update(state.RawHeading, state.ModulePositions);
                if (Double.isNaN(secondsUntilFound) && localization.getLocalizerPose().isPresent())
                    secondsUntilFound = timeSeconds;
                Thread.sleep(LOOP_PERIOD_MILLISECONDS);
            }
            drivetrain.setControl(new SwerveRequest.Idle());

            final Pose2d truePose = simulation.getTruePose();
            final double localizerErrorMeters = localization.getLocalizerPose().orElseThrow().getTranslation().getDistance(truePose.getTranslation());
            final double wheelErrorMeters = wheelOdometry.getPose().getTranslation().getDistance(truePose.getTranslation());
            System.out.printf("found after %.2f s; at the end, the localizer is %.3f m from the true pose and the wheels alone %.3f m%n",
                    secondsUntilFound, localizerErrorMeters, wheelErrorMeters);
            assertTrue(wheelErrorMeters > 0.04, "the wheels alone must drift, or the test checks nothing");
            assertTrue(secondsUntilFound < 3, "the localizer must find the robot from the pose solves");
            assertEquals(Health.OK, localization.getHealth());
            assertTrue(localizerErrorMeters < 0.03, "the localizer must follow the robot");
        }
    }
}
