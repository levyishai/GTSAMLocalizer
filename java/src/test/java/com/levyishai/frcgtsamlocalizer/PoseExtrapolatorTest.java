package com.levyishai.frcgtsamlocalizer;

import com.levyishai.frcgtsamlocalizer.result.Health;
import com.levyishai.frcgtsamlocalizer.result.InputProblemCounts;
import com.levyishai.frcgtsamlocalizer.result.LocalizerResult;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import org.junit.jupiter.api.Test;

import java.util.Collections;
import java.util.List;
import java.util.Optional;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PoseExtrapolatorTest {
    private static final double STEP_SECONDS = 0.004;
    private static final PoseStandardDeviations STANDARD_DEVIATIONS = new PoseStandardDeviations(0, 0, 0, 0, 0, 0);

    private static LocalizerResult createResult(boolean hasPose, double poseTimeSeconds, Pose3d fieldToRobot) {
        return new LocalizerResult(1, hasPose, poseTimeSeconds, fieldToRobot, false, Collections.nCopies(36, 0.0), 0, 0, 0, 0, Health.OK, 0,
                false, "", List.of(), List.of(), 0, Optional.empty(), new InputProblemCounts(0, 0, 0, 0, 0, 0, 0), 0, 0);
    }

    /**
     * @return an extrapolator with one second of steps of the given motion per second, from time 0
     */
    private static PoseExtrapolator createExtrapolator(double metersPerSecond, double radiansPerSecond) {
        final PoseExtrapolator extrapolator = new PoseExtrapolator(2);
        for (int i = 0; i < 250; i++)
            extrapolator.addOdometry(new OdometryStep(i * STEP_SECONDS, (i + 1) * STEP_SECONDS,
                    new Transform3d(metersPerSecond * STEP_SECONDS, 0, 0, new Rotation3d(0, 0, radiansPerSecond * STEP_SECONDS)), STANDARD_DEVIATIONS));
        return extrapolator;
    }

    @Test
    void poseMovesForwardAndBackWithOdometry() {
        final PoseExtrapolator extrapolator = createExtrapolator(1, 0);
        final LocalizerResult result = createResult(true, 0.5, new Pose3d(2, 3, 0, new Rotation3d()));

        assertEquals(2.2, extrapolator.getPoseAt(result, 0.7).orElseThrow().getX(), 1e-9);
        assertEquals(1.8, extrapolator.getPoseAt(result, 0.3).orElseThrow().getX(), 1e-9);
        assertEquals(2.002, extrapolator.getPoseAt(result, 0.502).orElseThrow().getX(), 1e-9);
        assertEquals(2.5, extrapolator.getNewestPose(result).orElseThrow().getX(), 1e-9);
        assertEquals(3, extrapolator.getNewestPose(result).orElseThrow().getY(), 1e-9);
    }

    @Test
    void poseTurnsWithOdometry() {
        final PoseExtrapolator extrapolator = createExtrapolator(0, 1);
        final LocalizerResult result = createResult(true, 0.5, new Pose3d(2, 3, 0, new Rotation3d()));

        assertEquals(0.1, extrapolator.getPoseAt(result, 0.6).orElseThrow().getRotation().getZ(), 1e-9);
        assertEquals(0.001, extrapolator.getPoseAt(result, 0.501).orElseThrow().getRotation().getZ(), 1e-9);
    }

    @Test
    void nothingOutsideTheOdometryOrWithoutAPose() {
        final PoseExtrapolator extrapolator = createExtrapolator(1, 0);

        assertTrue(extrapolator.getPoseAt(createResult(true, 0.5, new Pose3d()), 1.1).isEmpty());
        assertTrue(extrapolator.getPoseAt(createResult(true, 0.5, new Pose3d()), -0.1).isEmpty());
        assertTrue(extrapolator.getPoseAt(createResult(false, 0.5, new Pose3d()), 0.6).isEmpty());
        assertTrue(extrapolator.getPoseAt(null, 0.6).isEmpty());
    }

    /**
     * A step that starts before the newest one ends means the clock changed, so the old history cannot move poses anymore.
     */
    @Test
    void clockChangeStartsTheHistoryOver() {
        final PoseExtrapolator extrapolator = createExtrapolator(1, 0);
        extrapolator.addOdometry(new OdometryStep(0.1, 0.104, new Transform3d(), STANDARD_DEVIATIONS));

        assertTrue(extrapolator.getPoseAt(createResult(true, 0.5, new Pose3d()), 0.7).isEmpty());
        assertEquals(0.104, extrapolator.getNewestOdometryTimeSeconds().orElseThrow(), 1e-12);
    }

    /**
     * A step with a NaN time or motion, or one that ends before it starts, is ignored, so it can neither stop old steps from being forgotten
     * nor turn poses into NaN.
     */
    @Test
    void invalidStepsAreIgnored() {
        final PoseExtrapolator extrapolator = createExtrapolator(1, 0);
        extrapolator.addOdometry(new OdometryStep(Double.NaN, 1.004, new Transform3d(), STANDARD_DEVIATIONS));
        extrapolator.addOdometry(new OdometryStep(1.0, 0.99, new Transform3d(), STANDARD_DEVIATIONS));
        extrapolator.addOdometry(new OdometryStep(1.0, 1.004, new Transform3d(Double.NaN, 0, 0, new Rotation3d()), STANDARD_DEVIATIONS));

        assertEquals(1.0, extrapolator.getNewestOdometryTimeSeconds().orElseThrow(), 1e-12);
        assertEquals(2.5, extrapolator.getNewestPose(createResult(true, 0.5, new Pose3d(2, 3, 0, new Rotation3d()))).orElseThrow().getX(), 1e-9);
    }

    /**
     * Until a result of the reset's cycle or later arrives, the newest result is from before the reset, so the pose starts from the reset.
     */
    @Test
    void resetNewerThanTheResultIsUsed() {
        final PoseExtrapolator extrapolator = createExtrapolator(1, 0);
        extrapolator.addReset(10, new PoseReset(0.8, new Pose3d(5, 1, 0, new Rotation3d()), STANDARD_DEVIATIONS));
        final LocalizerResult olderResult = new LocalizerResult(9, true, 0.5, new Pose3d(2, 3, 0, new Rotation3d()), false,
                Collections.nCopies(36, 0.0), 0, 0, 0, 0, Health.OK, 0, false, "", List.of(), List.of(), 0, Optional.empty(),
                new InputProblemCounts(0, 0, 0, 0, 0, 0, 0), 0, 0);
        final LocalizerResult newerResult = new LocalizerResult(10, true, 0.9, new Pose3d(5.1, 1, 0, new Rotation3d()), false,
                Collections.nCopies(36, 0.0), 0, 0, 0, 0, Health.OK, 0, false, "", List.of(), List.of(), 0, Optional.empty(),
                new InputProblemCounts(0, 0, 0, 0, 0, 0, 0), 0, 0);

        assertEquals(5.2, extrapolator.getNewestPose(olderResult).orElseThrow().getX(), 1e-9);
        assertEquals(5.2, extrapolator.getNewestPose(null).orElseThrow().getX(), 1e-9);
        assertEquals(5.2, extrapolator.getNewestPose(newerResult).orElseThrow().getX(), 1e-9);
        assertEquals(1, extrapolator.getNewestPose(newerResult).orElseThrow().getY(), 1e-9);
    }

    @Test
    void oldStepsAreForgotten() {
        final PoseExtrapolator extrapolator = new PoseExtrapolator(0.1);
        for (int i = 0; i < 250; i++)
            extrapolator.addOdometry(new OdometryStep(i * STEP_SECONDS, (i + 1) * STEP_SECONDS, new Transform3d(), STANDARD_DEVIATIONS));

        assertTrue(extrapolator.getPoseAt(createResult(true, 0.95, new Pose3d()), 0.5).isEmpty());
        assertTrue(extrapolator.getPoseAt(createResult(true, 0.95, new Pose3d()), 0.92).isPresent());
    }
}
