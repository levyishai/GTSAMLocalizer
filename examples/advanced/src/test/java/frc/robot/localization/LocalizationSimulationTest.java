package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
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
    private static final double DRIVING_SECONDS = 6, TOTAL_SECONDS = 7;
    private static final double SPEED_METERS_PER_SECOND = 0.5;
    private static final int FAILURE_LOOP = 150;

    @BeforeAll
    static void startSimulation() {
        assertTrue(HAL.initialize(500, 0));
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
                if (Double.isNaN(secondsUntilFound) && localization.getPose().isPresent())
                    secondsUntilFound = timeSeconds;
                Thread.sleep(LOOP_PERIOD_MILLISECONDS);
            }
            drivetrain.setControl(new SwerveRequest.Idle());

            final Pose2d truePose = simulation.getTruePose();
            final double localizerErrorMeters = localization.getPose().orElseThrow().getTranslation().getDistance(truePose.getTranslation());
            final double wheelErrorMeters = wheelOdometry.getPoseMeters().getTranslation().getDistance(truePose.getTranslation());
            System.out.printf("found after %.2f s; at the end, the localizer is %.3f m from the true pose and the wheels alone %.3f m%n",
                    secondsUntilFound, localizerErrorMeters, wheelErrorMeters);
            assertTrue(wheelErrorMeters > 0.04, "the wheels alone must drift, or the test checks nothing");
            assertTrue(secondsUntilFound < 3, "the localizer must find the robot from the pose solves");
            assertEquals(Health.OK, localization.getHealth());
            assertTrue(localizerErrorMeters < 0.03, "the localizer must follow the robot");
        }
    }

    /**
     * The solver fails while the robot drives. The localizer must be started again at the pose the robot had, so the pose stays with the robot
     * through the failure.
     */
    @Test
    void aLocalizerThatFailsIsStartedAgainWhereTheRobotIs() throws InterruptedException {
        try (Drivetrain drivetrain = TunerConstants.createDrivetrain(); GTSAMAsyncRunner runner = new GTSAMAsyncRunner()) {
            drivetrain.resetPose(START_POSE);
            final VisionSimulation simulation = new VisionSimulation(drivetrain);
            simulation.resetTruePose(START_POSE);
            final Localization localization = new Localization(drivetrain, runner);
            final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric().withVelocityY(SPEED_METERS_PER_SECOND);
            boolean wasLostAfterFailure = false;

            for (int loop = 0; loop < 2 * FAILURE_LOOP; loop++) {
                if (loop == FAILURE_LOOP) {
                    assertEquals(Health.OK, localization.getHealth());
                    runner.injectNativeFault();
                }
                drivetrain.setControl(drive);
                simulation.update();
                localization.update();
                if (loop >= FAILURE_LOOP) {
                    wasLostAfterFailure |= localization.getHealth() == Health.LOST;
                    final double errorMeters =
                            localization.getPose().orElseThrow().getTranslation().getDistance(simulation.getTruePose().getTranslation());
                    assertTrue(errorMeters < 0.08, "the pose is " + errorMeters + " m from the robot, " + (loop - FAILURE_LOOP) + " loops after the failure");
                }
                Thread.sleep(LOOP_PERIOD_MILLISECONDS);
            }

            assertTrue(wasLostAfterFailure, "the failure must show in the health");
            assertEquals(Health.OK, localization.getHealth());
        }
    }
}
