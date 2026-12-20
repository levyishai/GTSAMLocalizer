package com.levyishai.gtsamlocalizer.result;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N6;

import java.util.List;
import java.util.Optional;

/**
 * The localizer's result for one cycle's batch.
 *
 * @param poseTimeSeconds                 the robot clock time of the pose: the newest odometry when the batch was solved
 * @param covariance                      the pose's 6 by 6 covariance in row-major order, in GTSAM's order {roll, pitch, yaw, x, y, z}, in the
 *                                        robot's own frame
 * @param covarianceAgeSeconds            how old the covariance is, since it is recalculated only every so often
 * @param fieldXStandardDeviationMeters   the position's standard deviation along the field's x axis, and likewise for the next two
 * @param secondsSinceLastAcceptedFrame   seconds since the last accepted tag frame, or since the last reset or reinit after it
 * @param estimationReport                when any quantity is estimated: the estimates, at most once per report interval
 */
public record GTSAMLocalizerResult(long cycleID, boolean hasPose, double poseTimeSeconds, Pose3d fieldToRobot, boolean hasCovariance,
                              List<Double> covariance, double covarianceAgeSeconds, double fieldXStandardDeviationMeters,
                              double fieldYStandardDeviationMeters, double headingStandardDeviationRadians, Health health,
                              double secondsSinceLastAcceptedFrame, boolean isFaulted, String faultMessage, List<FrameReport> frameReports,
                              List<ReinitEvent> reinitEvents, int reinitCount, Optional<EstimationReport> estimationReport,
                              InputProblemCounts inputProblemCounts, long variableCount, long factorCount) {
    public static final int COVARIANCE_SIZE = 6;

    /**
     * @return the covariance as a matrix
     */
    public Matrix<N6, N6> getCovarianceMatrix() {
        final Matrix<N6, N6> matrix = new Matrix<>(N6.instance, N6.instance);
        for (int row = 0; row < COVARIANCE_SIZE; row++)
            for (int column = 0; column < COVARIANCE_SIZE; column++)
                matrix.set(row, column, covariance.get(row * COVARIANCE_SIZE + column));
        return matrix;
    }
}
