/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

import java.util.List;

/**
 * Batches of a robot driving straight along the field's x axis from (2, 3), with odometry only: 5 steps of 4 ms per 20 ms cycle, and a reset
 * at the start.
 */
public final class TestBatches {
    public static final double LOOP_PERIOD_SECONDS = 0.02;
    public static final double START_X_METERS = 2, START_Y_METERS = 3;
    public static final int UNKNOWN_CAMERA_ID = 7;
    private static final int STEPS_PER_CYCLE = 5;
    private static final PoseStandardDeviations STEP_STANDARD_DEVIATIONS = new PoseStandardDeviations(0.001, 0.001, 0.001, 0.001, 0.001, 0.001);

    private TestBatches() {
    }

    /**
     * @param cycle           the cycle, from 1
     * @param metersPerSecond the robot's speed
     * @param shouldAddFrame  whether to add a frame from a camera the config does not know, which the localizer rejects
     */
    public static GTSAMCycleBatch createDrivingBatch(long cycle, double metersPerSecond, boolean shouldAddFrame) {
        final double cycleStartSeconds = (cycle - 1) * LOOP_PERIOD_SECONDS;
        final double stepSeconds = LOOP_PERIOD_SECONDS / STEPS_PER_CYCLE;
        final GTSAMCycleBatch batch = new GTSAMCycleBatch(cycle, cycle * LOOP_PERIOD_SECONDS);
        for (int i = 0; i < STEPS_PER_CYCLE; i++) {
            final double startSeconds = cycleStartSeconds + i * stepSeconds;
            batch.addOdometry(new OdometryStep(startSeconds, startSeconds + stepSeconds,
                    new Transform3d(metersPerSecond * stepSeconds, 0, 0, new Rotation3d()), STEP_STANDARD_DEVIATIONS));
        }
        if (cycle == 1)
            batch.addReset(new PoseReset(0, new Pose3d(START_X_METERS, START_Y_METERS, 0, new Rotation3d()),
                    new PoseStandardDeviations(0.02, 0.02, 0.001, 0.001, 0.001, 0.02)));
        if (shouldAddFrame)
            batch.addTagFrame(new TagFrame(UNKNOWN_CAMERA_ID, cycleStartSeconds, List.of(new TagObservation(1, new double[8]))));
        return batch;
    }

    public static GTSAMCycleBatch createDrivingBatch(long cycle, double metersPerSecond) {
        return createDrivingBatch(cycle, metersPerSecond, false);
    }
}
