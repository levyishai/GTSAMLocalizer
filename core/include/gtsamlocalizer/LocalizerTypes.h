#pragma once

#include <gtsam/geometry/Pose3.h>

#include <array>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer {
    /**
     * Standard deviations of a pose, in the robot's own frame: meters for x, y and z, and radians for roll, pitch and yaw.
     */
    struct PoseStandardDeviations {
        double x = 0;
        double y = 0;
        double z = 0;
        double roll = 0;
        double pitch = 0;
        double yaw = 0;
    };

    /**
     * What one swerve module's sensors read over an odometry step, before anything is fitted to it.
     */
    struct SwerveModuleReading {
        /** The change of the module's drive distance over the step, in meters, negative when it drove backwards. */
        double driveDistanceChangeMeters = 0;
        /** The module's steering angle at the step's start and at its end, in radians, counter-clockwise from the robot's forward. */
        double startSteeringAngleRadians = 0;
        double endSteeringAngleRadians = 0;
    };

    /**
     * One odometry step: how the robot moved, in its own frame, between two times.
     * <p>
     * Every time the localizer takes or returns is in seconds on one clock, the one the odometry and the camera timestamps use (on a WPILib
     * robot, the FPGA timestamp).
     */
    struct OdometryStep {
        double startTimeSeconds = 0;
        double endTimeSeconds = 0;
        gtsam::Pose3 motion;
        PoseStandardDeviations standardDeviations;

        /*
         * Quality signals, all optional. The localizer does not use them: they ride along in batch files, so the offline tools can calibrate
         * the wheel scale from in-place spins and fit the odometry noise. Unknown values are NaN and false.
         */
        /** The yaw change the wheels alone imply over the step, in radians, which differs from the motion's when the rotation is the gyro's. */
        double wheelYawChangeRadians = std::numeric_limits<double>::quiet_NaN();
        /** What the wheels measured that no rigid chassis motion explains, in meters (the kinematic residual of a swerve fit). */
        double kinematicResidualMeters = std::numeric_limits<double>::quiet_NaN();
        /** Whether a collision or airtime was detected during the step or shortly before it. */
        bool isCollisionDetected = false;
        /** Whether the gyro was set during the step, so its rotation came from the wheels instead of the gyro. */
        bool isGyroJump = false;

        /*
         * Raw readings, optional and unused by the localizer in the same way: they ride along in batch files, so the offline tools can
         * calibrate the swerve modules. A step without them has NaN and no module readings.
         */
        /** The gyro's yaw change over the step as it was read, in radians. On a gyro jump it holds the jump, which the motion does not. */
        double gyroYawChangeRadians = std::numeric_limits<double>::quiet_NaN();
        /** What each swerve module read over the step, in the order of the config's swerve module locations. */
        std::vector<SwerveModuleReading> moduleReadings;

        /**
         * The robot's roll and pitch at the step's end as the gyro read them, in radians, optional: positive roll leans the robot to its
         * right and positive pitch puts its nose down. The localizer uses them only with LocalizerConfig::GyroTilt::isEnabled, and takes a
         * step without them (NaN) as level.
         */
        double gyroRollRadians = std::numeric_limits<double>::quiet_NaN();
        double gyroPitchRadians = std::numeric_limits<double>::quiet_NaN();
    };

    /**
     * One detected tag: its ID and its 4 corners {x0, y0, x1, y1, x2, y2, x3, y3}, in distorted pixels, exactly as PhotonVision reports them.
     * The corners go counter-clockwise around the tag, starting at its bottom left corner.
     */
    struct TagObservation {
        int tagID = 0;
        std::array<double, 8> cornersPixels{};
    };

    /**
     * One camera frame: the camera's ID in the config, when the frame was captured, and the tags detected in it. A frame without tags is
     * ignored, so a caller can pass every frame a camera produced. Each frame must be passed once: one passed twice counts as two
     * independent measurements.
     */
    struct TagFrame {
        int cameraID = 0;
        double captureTimeSeconds = 0;
        std::vector<TagObservation> tags;
        /** A different robot-to-camera pose for this frame only, for a camera that moves. */
        std::optional<gtsam::Pose3> robotToCamera;
    };

    /**
     * Sets the robot's pose at a time, for example at the start of autonomous.
     */
    struct PoseReset {
        double timeSeconds = 0;
        gtsam::Pose3 fieldToRobot;
        PoseStandardDeviations standardDeviations;
    };

    /**
     * A robot pose from a solve that does not use the localizer, such as PhotonVision's multi-tag or single-tag result. Candidates are used
     * only to reinitialize the localizer when it is lost or asked to.
     */
    struct PoseCandidate {
        int cameraID = 0;
        /** The capture time of the frame it was solved from. */
        double timeSeconds = 0;
        gtsam::Pose3 fieldToRobot;
        /** The solve's pose ambiguity, which only a single-tag candidate needs (PhotonVision's getPoseAmbiguity). */
        double ambiguity = 0;
        /** How many tags the solve used. */
        int tagCount = 0;
    };

    /**
     * Everything that arrived during one robot loop cycle. The localizer processes one batch per cycle, in order.
     */
    struct CycleBatch {
        int64_t cycleID = 0;
        /**
         * The robot clock when the batch was closed, in seconds. Health and the buffers use it, so they keep advancing when odometry stops.
         * Zero means unknown, and then only the odometry time is used. A cycle time more than the LOST time plus a second past the newest
         * odometry is ignored, so one bad value cannot hold the health at LOST.
         */
        double cycleTimeSeconds = 0;
        std::vector<OdometryStep> odometry;
        std::vector<PoseReset> resets;
        std::vector<TagFrame> tagFrames;
        std::vector<PoseCandidate> poseCandidates;
        /** Asks for a reinitialization from the pose candidates even when the localizer is not lost, for example from a driver's button. */
        bool shouldReinit = false;
        /**
         * Freezes the map: from this batch on, every estimated quantity becomes a constant at its current estimate. The robot pose is kept.
         * It is an input, like the rest of the batch, so a replay freezes at the same moment.
         */
        bool shouldFreezeMap = false;
    };

    /**
     * How recently the localizer had an accepted tag frame, or a reset: OK, then DEGRADED and LOST after the config's degradedAfterSeconds
     * and lostAfterSeconds.
     */
    enum class Health {
        OK = 0,
        DEGRADED = 1,
        LOST = 2
    };

    enum class FrameDecision {
        ACCEPTED = 0,
        REJECTED_CHI_SQUARE = 1,
        REJECTED_TOO_OLD = 2,
        REJECTED_TOO_NEW = 3,
        REJECTED_NOT_INITIALIZED = 4,
        REJECTED_UNKNOWN_CAMERA = 5,
        REJECTED_NO_KNOWN_TAGS = 6,
        /** A corner is behind the camera, or outside the part of the view the lens model describes. */
        REJECTED_OUT_OF_VIEW = 7,
        REJECTED_INVALID = 8
    };

    struct FrameReport {
        int cameraID = 0;
        double captureTimeSeconds = 0;
        FrameDecision decision = FrameDecision::REJECTED_INVALID;
        double chiSquare = 0;
        double chiSquareThreshold = 0;
        double rmsPixelError = 0;
        std::vector<int> tagIDs;
    };

    /**
     * A reinitialization, with the evidence behind it.
     */
    struct ReinitEvent {
        double timeSeconds = 0;
        bool wasRequested = false;
        bool hadPreviousPose = false;
        gtsam::Pose3 previousPose;
        gtsam::Pose3 newPose;
        double distanceMeters = 0;
        /**
         * How far the new pose is from the graph's pose, in the graph's own standard deviations (x, y and heading together), or zero
         * without a graph pose.
         */
        double distanceStandardDeviations = 0;
        int agreeingCandidates = 0;
        int agreeingCameras = 0;
        /** The agreeing candidates, as they arrived. */
        std::vector<PoseCandidate> candidates;
        /** Whether the reinit changed the heading too, because the candidates disagreed with the graph's (gyro) heading persistently. */
        bool isHeadingCorrected = false;
        /** The tag frames accepted and rejected since the previous reinit, or since the start. */
        int acceptedFramesSincePreviousReinit = 0;
        int rejectedFramesSincePreviousReinit = 0;
    };

    /** A quantity the localizer can estimate. */
    enum class QuantityKind {
        TAG_POSE = 0,
        CAMERA_MOUNT = 1,
        CAMERA_INTRINSICS = 2,
        CAMERA_TIME_OFFSET = 3,
        ODOMETRY_SCALE = 4
    };

    /**
     * One estimated quantity's current estimate, and how much the data has told about it.
     */
    struct QuantityEstimate {
        QuantityKind kind = QuantityKind::TAG_POSE;
        /** The tag ID or camera ID, or 0 for the odometry scale. */
        int id = 0;
        /**
         * The value: a pose as {x, y, z, roll, pitch, yaw} (meters and radians), the 12 intrinsics, a time offset in seconds, or the scale.
         */
        std::vector<double> value;
        /** The value it started from: the layout or the config, or a loaded map. */
        std::vector<double> startValue;
        /**
         * The standard deviations now, and in the configured prior, in the quantity's own tangent space: for a pose, {roll, pitch, yaw, x, y, z}
         * in its own frame.
         */
        std::vector<double> standardDeviations;
        std::vector<double> priorStandardDeviations;
        /**
         * Whether the data tightened it: some standard deviation is below half its prior's. If not, the data has not helped so far, and the
         * quantity is unobservable with this data.
         */
        bool isTightened = false;
    };

    /** How a tag was seen in the accepted frames. View angles are between the tag's face normal and the direction to the camera. */
    struct TagObservationStatistics {
        int frameCount = 0;
        double minimumDistanceMeters = 0;
        double maximumDistanceMeters = 0;
        double minimumViewAngleRadians = 0;
        double maximumViewAngleRadians = 0;
        /** The RMS pixel error of the tag's corners in accepted frames, before the frame was added. */
        double rmsPixelError = 0;
    };

    struct EstimationReport {
        double timeSeconds = 0;
        std::vector<QuantityEstimate> quantities;
        std::map<int, TagObservationStatistics> tagStatistics;
    };

    /**
     * Counts of input problems since the localizer was created.
     */
    struct InputProblemCounts {
        /** Inputs dropped as invalid. */
        int odometry = 0;
        int resets = 0;
        int tagFrames = 0;
        int poseCandidates = 0;
        int unknownTags = 0;
        /** Gaps between odometry steps, bridged by a step that says the robot may have moved anywhere it could reach in the gap. */
        int odometryGaps = 0;
        /** Jumps of the odometry time too large to bridge. Each one starts the graph over, without a pose, until a reset or a reinit. */
        int odometryTimeJumps = 0;
    };

    /** The result of one batch. */
    struct CycleResult {
        int64_t cycleID = 0;

        bool hasPose = false;
        /** The pose's time: the newest odometry time the localizer has. */
        double poseTimeSeconds = 0;
        gtsam::Pose3 fieldToRobot;
        /**
         * The covariance of the pose, in GTSAM's order {roll, pitch, yaw rotation, x, y, z translation}, in the robot's own frame.
         */
        bool hasCovariance = false;
        gtsam::Matrix6 covariance = gtsam::Matrix6::Zero();
        double covarianceAgeSeconds = 0;
        /** The position's standard deviations along the field's x and y axes, and the heading's standard deviation. */
        double fieldXStandardDeviationMeters = 0;
        double fieldYStandardDeviationMeters = 0;
        double headingStandardDeviationRadians = 0;

        Health health = Health::LOST;
        /**
         * Seconds since the last accepted tag frame, or since the last reset or reinit if no frame was accepted after it. A reset is a pose
         * the caller trusts, such as the start of autonomous, so it counts as a fresh fix for the health.
         */
        double secondsSinceLastAcceptedFrame = 0;

        bool isFaulted = false;
        std::string faultMessage;

        std::vector<FrameReport> frameReports;
        std::vector<ReinitEvent> reinitEvents;
        /** The reinitializations since the localizer was created. */
        int reinitCount = 0;
        /** When any quantity is estimated: the estimates, at most once per report interval. */
        std::optional<EstimationReport> estimationReport;
        InputProblemCounts inputProblemCounts;
        uint64_t variableCount = 0;
        uint64_t factorCount = 0;
    };

    /** How an offline batch solve of the smoother's window (Localizer::refineMap) went. */
    struct RefineSummary {
        int iterations = 0;
        /** Whether the solve stopped because it converged, not because it reached the most iterations or could not lower the error. */
        bool isConverged = false;
    };
}
