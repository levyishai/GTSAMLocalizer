package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.result.InputProblemCounts;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import org.junit.jupiter.api.Test;

import java.util.Collections;
import java.util.List;
import java.util.Optional;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class GTSAMSmartPoseProviderTest {
    private static final double STEP_SECONDS = 0.004;
    private static final PoseStandardDeviations STANDARD_DEVIATIONS = new PoseStandardDeviations(0, 0, 0, 0, 0, 0);

    private static GTSAMLocalizerResult createResult(boolean hasPose, double poseTimeSeconds, Pose3d fieldToRobot) {
        return new GTSAMLocalizerResult(1, hasPose, poseTimeSeconds, fieldToRobot, false, Collections.nCopies(36, 0.0), 0, 0, 0, 0, Health.OK, 0,
                false, "", List.of(), List.of(), 0, Optional.empty(), new InputProblemCounts(0, 0, 0, 0, 0, 0, 0), 0, 0, List.of());
    }

    /**
     * @return a pose provider with one second of steps of the given motion per second, from time 0
     */
    private static GTSAMSmartPoseProvider createPoseProvider(double metersPerSecond, double radiansPerSecond) {
        final GTSAMSmartPoseProvider poseProvider = new GTSAMSmartPoseProvider(2);
        addSteps(poseProvider, metersPerSecond, radiansPerSecond);
        return poseProvider;
    }

    private static void addSteps(GTSAMSmartPoseProvider poseProvider, double metersPerSecond, double radiansPerSecond) {
        for (int i = 0; i < 250; i++)
            poseProvider.addOdometry(new OdometryStep(i * STEP_SECONDS, (i + 1) * STEP_SECONDS,
                    new Transform3d(metersPerSecond * STEP_SECONDS, 0, 0, new Rotation3d(0, 0, radiansPerSecond * STEP_SECONDS)), STANDARD_DEVIATIONS));
    }

    @Test
    void poseMovesForwardAndBackWithOdometry() {
        final GTSAMSmartPoseProvider poseProvider = createPoseProvider(1, 0);
        final GTSAMLocalizerResult result = createResult(true, 0.5, new Pose3d(2, 3, 0, new Rotation3d()));

        assertEquals(2.2, poseProvider.getPoseAt(result, 0.7).orElseThrow().getX(), 1e-9);
        assertEquals(1.8, poseProvider.getPoseAt(result, 0.3).orElseThrow().getX(), 1e-9);
        assertEquals(2.002, poseProvider.getPoseAt(result, 0.502).orElseThrow().getX(), 1e-9);
        assertEquals(2.5, poseProvider.getNewestPose(result).orElseThrow().getX(), 1e-9);
        assertEquals(3, poseProvider.getNewestPose(result).orElseThrow().getY(), 1e-9);
    }

    @Test
    void poseTurnsWithOdometry() {
        final GTSAMSmartPoseProvider poseProvider = createPoseProvider(0, 1);
        final GTSAMLocalizerResult result = createResult(true, 0.5, new Pose3d(2, 3, 0, new Rotation3d()));

        assertEquals(0.1, poseProvider.getPoseAt(result, 0.6).orElseThrow().getRotation().getZ(), 1e-9);
        assertEquals(0.001, poseProvider.getPoseAt(result, 0.501).orElseThrow().getRotation().getZ(), 1e-9);
    }

    @Test
    void nothingOutsideTheOdometryOrWithoutAPose() {
        final GTSAMSmartPoseProvider poseProvider = createPoseProvider(1, 0);

        assertTrue(poseProvider.getPoseAt(createResult(true, 0.5, new Pose3d()), 1.1).isEmpty());
        assertTrue(poseProvider.getPoseAt(createResult(true, 0.5, new Pose3d()), -0.1).isEmpty());
        assertTrue(poseProvider.getPoseAt(createResult(false, 0.5, new Pose3d()), 0.6).isEmpty());
        assertTrue(poseProvider.getPoseAt(null, 0.6).isEmpty());
    }

    /**
     * A step that starts before the newest one ends means the clock changed, so the old history cannot move poses anymore.
     */
    @Test
    void clockChangeStartsTheHistoryOver() {
        final GTSAMSmartPoseProvider poseProvider = createPoseProvider(1, 0);
        poseProvider.addOdometry(new OdometryStep(0.1, 0.104, new Transform3d(), STANDARD_DEVIATIONS));

        assertTrue(poseProvider.getPoseAt(createResult(true, 0.5, new Pose3d()), 0.7).isEmpty());
        assertEquals(0.104, poseProvider.getNewestOdometryTimeSeconds().orElseThrow(), 1e-12);
    }

    /**
     * A step with a NaN time or motion, or one that does not end after it starts, is ignored, so it can neither stop old steps from being
     * forgotten nor turn poses into NaN, and a zero-length step cannot move the pose.
     */
    @Test
    void invalidStepsAreIgnored() {
        final GTSAMSmartPoseProvider poseProvider = createPoseProvider(1, 0);
        poseProvider.addOdometry(new OdometryStep(Double.NaN, 1.004, new Transform3d(), STANDARD_DEVIATIONS));
        poseProvider.addOdometry(new OdometryStep(1.0, 0.99, new Transform3d(), STANDARD_DEVIATIONS));
        poseProvider.addOdometry(new OdometryStep(1.0, 1.0, new Transform3d(0.3, 0, 0, new Rotation3d()), STANDARD_DEVIATIONS));
        poseProvider.addOdometry(new OdometryStep(1.0, 1.004, new Transform3d(Double.NaN, 0, 0, new Rotation3d()), STANDARD_DEVIATIONS));

        assertEquals(1.0, poseProvider.getNewestOdometryTimeSeconds().orElseThrow(), 1e-12);
        assertEquals(2.5, poseProvider.getNewestPose(createResult(true, 0.5, new Pose3d(2, 3, 0, new Rotation3d()))).orElseThrow().getX(), 1e-9);
    }

    /**
     * Until a result of the reset's cycle or later arrives, the newest result is from before the reset, so the pose starts from the reset.
     */
    @Test
    void resetNewerThanTheResultIsUsed() {
        final GTSAMSmartPoseProvider poseProvider = createPoseProvider(1, 0);
        poseProvider.addReset(10, new PoseReset(0.8, new Pose3d(5, 1, 0, new Rotation3d()), STANDARD_DEVIATIONS));
        final GTSAMLocalizerResult olderResult = new GTSAMLocalizerResult(9, true, 0.5, new Pose3d(2, 3, 0, new Rotation3d()), false,
                Collections.nCopies(36, 0.0), 0, 0, 0, 0, Health.OK, 0, false, "", List.of(), List.of(), 0, Optional.empty(),
                new InputProblemCounts(0, 0, 0, 0, 0, 0, 0), 0, 0, List.of());
        final GTSAMLocalizerResult newerResult = new GTSAMLocalizerResult(10, true, 0.9, new Pose3d(5.1, 1, 0, new Rotation3d()), false,
                Collections.nCopies(36, 0.0), 0, 0, 0, 0, Health.OK, 0, false, "", List.of(), List.of(), 0, Optional.empty(),
                new InputProblemCounts(0, 0, 0, 0, 0, 0, 0), 0, 0, List.of());

        assertEquals(5.2, poseProvider.getNewestPose(olderResult).orElseThrow().getX(), 1e-9);
        assertEquals(5.2, poseProvider.getNewestPose(null).orElseThrow().getX(), 1e-9);
        assertEquals(5.2, poseProvider.getNewestPose(newerResult).orElseThrow().getX(), 1e-9);
        assertEquals(1, poseProvider.getNewestPose(newerResult).orElseThrow().getY(), 1e-9);
    }

    private static GTSAMLocalizerResult createResult(long cycleID, boolean hasPose, double poseTimeSeconds, Pose3d fieldToRobot) {
        return new GTSAMLocalizerResult(cycleID, hasPose, poseTimeSeconds, fieldToRobot, false, Collections.nCopies(36, 0.0), 0, 0, 0, 0, Health.OK,
                0, false, "", List.of(), List.of(), 0, Optional.empty(), new InputProblemCounts(0, 0, 0, 0, 0, 0, 0), 0, 0, List.of());
    }

    /**
     * A reset stamped now is ahead of the newest odometry, so the result of its own cycle still has the pose from before it. The provider keeps
     * to the reset until a result's pose is at the reset's time.
     */
    @Test
    void aResetAheadOfTheOdometryHoldsUntilAResultIncludesIt() {
        final GTSAMSmartPoseProvider poseProvider = createPoseProvider(1, 0);
        poseProvider.addReset(10, new PoseReset(1.005, new Pose3d(5, 1, 0, new Rotation3d()), STANDARD_DEVIATIONS));
        final Pose3d oldPose = new Pose3d(2, 3, 0, new Rotation3d());

        assertEquals(5, poseProvider.getNewestPose(createResult(9, true, 0.98, oldPose)).orElseThrow().getX(), 1e-9);
        assertEquals(5, poseProvider.getNewestPose(createResult(10, true, 1, oldPose)).orElseThrow().getX(), 1e-9);
        for (int i = 0; i < 5; i++)
            poseProvider.addOdometry(new OdometryStep(1 + i * STEP_SECONDS, 1 + (i + 1) * STEP_SECONDS,
                    new Transform3d(STEP_SECONDS, 0, 0, new Rotation3d()), STANDARD_DEVIATIONS));
        assertEquals(5.015, poseProvider.getNewestPose(createResult(10, true, 1, oldPose)).orElseThrow().getX(), 1e-9);
        assertEquals(6, poseProvider.getNewestPose(createResult(11, true, 1.02, new Pose3d(6, 1, 0, new Rotation3d()))).orElseThrow().getX(), 1e-9);
    }

    /**
     * Before the first pose, a result without one may only mean that the reset is still waiting for the odometry. Later it means that there is
     * no pose, and so does a fault.
     */
    @Test
    void aResultWithoutAPoseEndsAResetsHoldOnlyLater() {
        final GTSAMSmartPoseProvider poseProvider = createPoseProvider(1, 0);
        poseProvider.addReset(10, new PoseReset(0.9, new Pose3d(5, 1, 0, new Rotation3d()), STANDARD_DEVIATIONS));

        assertEquals(5.1, poseProvider.getNewestPose(createResult(10, false, 0, new Pose3d())).orElseThrow().getX(), 1e-9);
        for (int i = 0; i < 50; i++)
            poseProvider.addOdometry(new OdometryStep(1 + i * STEP_SECONDS, 1 + (i + 1) * STEP_SECONDS, new Transform3d(), STANDARD_DEVIATIONS));
        assertTrue(poseProvider.getNewestPose(createResult(11, false, 0, new Pose3d())).isEmpty());
    }

    @Test
    void oldStepsAreForgotten() {
        final GTSAMSmartPoseProvider poseProvider = new GTSAMSmartPoseProvider(0.1);
        for (int i = 0; i < 250; i++)
            poseProvider.addOdometry(new OdometryStep(i * STEP_SECONDS, (i + 1) * STEP_SECONDS, new Transform3d(), STANDARD_DEVIATIONS));

        assertTrue(poseProvider.getPoseAt(createResult(true, 0.95, new Pose3d()), 0.5).isEmpty());
        assertTrue(poseProvider.getPoseAt(createResult(true, 0.95, new Pose3d()), 0.92).isPresent());
    }

    @Test
    void aHistoryThatIsNegativeOrNotFiniteIsRefused() {
        assertThrows(IllegalArgumentException.class, () -> new GTSAMSmartPoseProvider(-1.0));
        assertThrows(IllegalArgumentException.class, () -> new GTSAMSmartPoseProvider(Double.NaN));
    }

    @Test
    void anOdometryScaleThatIsNotAboveZeroIsRefused() {
        assertThrows(IllegalArgumentException.class, () -> new GTSAMSmartPoseProvider(1, 0));
        assertThrows(IllegalArgumentException.class, () -> new GTSAMSmartPoseProvider(1, Double.NaN));
    }

    /**
     * With an odometry scale the robot moves that many times farther than its odometry reports, forward in time and back, and turns as much
     * as it reports.
     */
    @Test
    void theOdometryScaleStretchesTheMotion() {
        final GTSAMSmartPoseProvider poseProvider = new GTSAMSmartPoseProvider(2, 1.02);
        addSteps(poseProvider, 1, 1);
        final Pose3d unscaled = createPoseProvider(1, 1).getPoseAt(createResult(true, 0.5, new Pose3d()), 0.9).orElseThrow();

        final Pose3d scaled = poseProvider.getPoseAt(createResult(true, 0.5, new Pose3d()), 0.9).orElseThrow();

        assertEquals(1.02 * unscaled.getX(), scaled.getX(), 1e-9);
        assertEquals(1.02 * unscaled.getY(), scaled.getY(), 1e-9);
        assertEquals(unscaled.getRotation().getZ(), scaled.getRotation().getZ(), 1e-12);
        final Pose3d movedBack = poseProvider.getPoseAt(createResult(true, 0.9, scaled), 0.5).orElseThrow();
        assertEquals(0, movedBack.getTranslation().getNorm(), 1e-9);
    }

    @Test
    void aTimeThatIsNotFiniteHasNoPose() {
        final GTSAMSmartPoseProvider poseProvider = createPoseProvider(1, 0);
        poseProvider.addReset(1, new PoseReset(0.5, new Pose3d(), STANDARD_DEVIATIONS));

        assertTrue(poseProvider.getPoseAt(null, Double.NaN).isEmpty());
        assertTrue(poseProvider.getPoseAt(null, Double.POSITIVE_INFINITY).isEmpty());
    }

    /**
     * Steps overlapping by 10 microseconds, less than the tolerance the localizer's odometry history has too, follow each other, so the
     * history is kept.
     */
    @Test
    void stepsOverlappingWithinTheToleranceKeepTheHistory() {
        final GTSAMSmartPoseProvider poseProvider = new GTSAMSmartPoseProvider(1.0);
        poseProvider.addOdometry(new OdometryStep(0.0, 0.02, new Transform3d(0.05, 0, 0, new Rotation3d()), STANDARD_DEVIATIONS));
        poseProvider.addOdometry(new OdometryStep(0.02, 0.04, new Transform3d(0.05, 0, 0, new Rotation3d()), STANDARD_DEVIATIONS));
        poseProvider.addOdometry(new OdometryStep(0.04 - 1e-5, 0.06, new Transform3d(0.05, 0, 0, new Rotation3d()), STANDARD_DEVIATIONS));
        poseProvider.addReset(1, new PoseReset(0.02, new Pose3d(1, 2, 0, new Rotation3d()), STANDARD_DEVIATIONS));

        assertEquals(1.10, poseProvider.getNewestPose(null).orElseThrow().getX(), 1e-3);
    }

    @Test
    void aResetOlderThanTheNewestOneIsIgnored() {
        final GTSAMSmartPoseProvider poseProvider = createPoseProvider(1, 0);
        poseProvider.addReset(2, new PoseReset(0.5, new Pose3d(1, 2, 0, new Rotation3d()), STANDARD_DEVIATIONS));

        poseProvider.addReset(1, new PoseReset(0.6, new Pose3d(9, 9, 0, new Rotation3d()), STANDARD_DEVIATIONS));
        poseProvider.addReset(2, new PoseReset(0.4, new Pose3d(8, 8, 0, new Rotation3d()), STANDARD_DEVIATIONS));

        assertEquals(1, poseProvider.getPoseAt(null, 0.5).orElseThrow().getX(), 1e-9);
    }
}
