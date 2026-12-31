package com.levyishai.gtsamlocalizer.result;

import com.levyishai.gtsamlocalizer.result.proto.GTSAMLocalizerResultProto;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N6;
import edu.wpi.first.util.protobuf.ProtobufSerializable;

import java.util.List;
import java.util.Optional;

/**
 * The localizer's result for one cycle's batch. All times are robot clock seconds.
 * <p>
 * While the localizer is in its fault state, every result is faulted: {@code isFaulted} is true, {@code hasPose} is false and
 * {@code health} is LOST.
 * <p>
 * It is a WPILib protobuf type, with everything it holds, so anything that logs or publishes WPILib's serializable types takes it as one
 * value. A runner's status carries it the same way. AdvantageKit cannot tell which way to log a record that is also a serializable type,
 * so to log a result on its own with it, use its methods that take the protobuf type, with {@link #proto}.
 *
 * @param cycleID                         the batch's cycle ID
 * @param hasPose                         whether the localizer has a pose: false before its first reset or reinitialization, after a jump
 *                                        in the odometry time, and while faulted
 * @param poseTimeSeconds                 the time of the pose: the newest odometry when the batch was solved; zero without a pose
 * @param fieldToRobot                    the robot's pose on the field at that time; the identity without a pose
 * @param hasCovariance                   whether the covariance is filled
 * @param covariance                      the pose's 6 by 6 covariance, row by row, in GTSAM's order {roll, pitch, yaw, x, y, z} and in the
 *                                        robot's own frame; zeros without one
 * @param covarianceAgeSeconds            how long ago the covariance was calculated, since it is recalculated only every so often
 * @param fieldXStandardDeviationMeters   the position's standard deviation along the field's x axis, in meters
 * @param fieldYStandardDeviationMeters   the position's standard deviation along the field's y axis, in meters
 * @param headingStandardDeviationRadians the heading's standard deviation, in radians
 * @param health                          how recently a tag frame was accepted
 * @param secondsSinceLastAcceptedFrame   seconds since the last accepted tag frame, or since a newer reset or reinitialization
 * @param isFaulted                       whether the localizer is in its fault state, which lasts until a new localizer is created
 * @param faultMessage                    why it faulted; empty when it is not faulted
 * @param frameReports                    what happened to each tag frame decided while processing this batch
 * @param reinitEvents                    the reinitializations during this batch
 * @param reinitCount                     the reinitializations since the localizer was created
 * @param estimationReport                when anything is estimated, the estimates, at most once per report interval; otherwise empty
 * @param inputProblemCounts              the input problems since the localizer was created
 * @param variableCount                   the number of variables in the smoother, a measure of the solver's load
 * @param factorCount                     the number of factors in the smoother
 * @param turnedCameras                   the cameras that are turned on their mounts now, compared with how they were before; empty when none
 *                                        is, or when the config turns the check off. The localizer uses their frames as before: what to do
 *                                        about them is up to robot code
 */
public record GTSAMLocalizerResult(long cycleID, boolean hasPose, double poseTimeSeconds, Pose3d fieldToRobot, boolean hasCovariance,
                                   List<Double> covariance, double covarianceAgeSeconds, double fieldXStandardDeviationMeters,
                                   double fieldYStandardDeviationMeters, double headingStandardDeviationRadians, Health health,
                                   double secondsSinceLastAcceptedFrame, boolean isFaulted, String faultMessage,
                                   List<FrameReport> frameReports, List<ReinitEvent> reinitEvents, int reinitCount,
                                   Optional<EstimationReport> estimationReport, InputProblemCounts inputProblemCounts, long variableCount,
                                   long factorCount, List<TurnedCamera> turnedCameras) implements ProtobufSerializable {
    /** The covariance's number of rows and of columns. */
    public static final int COVARIANCE_SIZE = 6;
    /** The result as a WPILib protobuf type. */
    public static final GTSAMLocalizerResultProto proto = new GTSAMLocalizerResultProto();
    /** How the native localizer starts the fault message of a config or a map it could not be created from. */
    private static final String
            INVALID_CONFIG_FAULT_PREFIX = "Invalid config:",
            INVALID_MAP_FAULT_PREFIX = "Invalid map:";

    /**
     * @return the covariance as a 6 by 6 matrix, in the same order and frame
     */
    public Matrix<N6, N6> getCovarianceMatrix() {
        final Matrix<N6, N6> matrix = new Matrix<>(N6.instance, N6.instance);
        for (int row = 0; row < COVARIANCE_SIZE; row++)
            for (int column = 0; column < COVARIANCE_SIZE; column++)
                matrix.set(row, column, covariance.get(row * COVARIANCE_SIZE + column));
        return matrix;
    }

    /**
     * @return whether the fault is a config or a map the localizer could not be created from, which starting it again with the same config
     * and map cannot fix
     */
    public boolean isCreationFault() {
        return isFaulted && faultMessage != null &&
                (faultMessage.startsWith(INVALID_CONFIG_FAULT_PREFIX) || faultMessage.startsWith(INVALID_MAP_FAULT_PREFIX));
    }
}
