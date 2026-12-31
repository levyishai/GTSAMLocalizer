#pragma once

#include "Calibration.h"
#include "RobotCode.h"
#include "Validation.h"

#include <iosfwd>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    struct CamerasOptions {
        /** The trusted tag, or nothing for the config's reference tag. */
        std::optional<int> trustedTagID;
        /** The trusted tag's height, roll and pitch, or nothing for the layout's. */
        std::optional<double> tagHeightMeters;
        std::optional<double> tagRollRadians;
        std::optional<double> tagPitchRadians;
        bool shouldRefineIntrinsics = false;
        /**
         * Whether the time offsets are estimated (after the mounts, then jointly with them). When they are kept as they are, they are still
         * checked, with a warning for a camera that looks clearly late or early.
         */
        bool shouldEstimateTimeOffsets = true;
        bool shouldUseOtherTags = true;
        /** The default priors: CAD mounts are often a few centimeters and degrees off, and camera clocks a few milliseconds. */
        PoseStandardDeviations mountPriorStandardDeviations{0.05, 0.05, 0.05, 5 * 3.14159265358979323846 / 180, 5 * 3.14159265358979323846 / 180,
                                                            5 * 3.14159265358979323846 / 180};
        double timeOffsetPriorStandardDeviationSeconds = 0.02;
        /** A camera with fewer accepted frames of the trusted tag is not calibrated. */
        int minimumFrameCount = 50;
        /**
         * Tags to calibrate against instead of the trusted tag, as when refining the cameras against a learned field: they are held as they
         * are, every one of them judges each stage, and other tags are not used. Many tags in view at once also make the time offsets
         * well estimated.
         */
        std::optional<std::map<int, TagConfig>> heldTags;
        /** Whether the result is checked on logs it was not fitted on (see CamerasCalibrationResult::validation). */
        bool shouldValidate = true;
    };

    struct CameraCalibration {
        int cameraID = 0;
        gtsam::Pose3 startMount;
        gtsam::Pose3 mount;
        /** The mount's covariance in its own tangent space {roll, pitch, yaw, x, y, z}, when a kept stage estimated it. */
        std::optional<gtsam::Matrix> mountCovariance;
        bool isMountTightened = false;
        double startTimeOffsetSeconds = 0;
        double timeOffsetSeconds = 0;
        std::optional<double> timeOffsetStandardDeviationSeconds;
        bool isTimeOffsetTightened = false;
        CameraModel::Intrinsics startIntrinsics = CameraModel::Intrinsics::Zero();
        CameraModel::Intrinsics intrinsics = CameraModel::Intrinsics::Zero();
        std::optional<gtsam::Matrix> intrinsicsCovariance;
        bool areIntrinsicsTightened = false;
        std::vector<StageDecision> stages;

        /** Coverage, from the final evaluation: the trusted tag's accepted frames, their range of distances and view angles, and how far the
         * robot turned in place each way (left is counterclockwise, seen from above) while the camera saw the tag. Turning both ways is what
         * tells a time offset from a yaw of the mount. */
        int frameCount = 0;
        double minimumDistanceMeters = NAN;
        double maximumDistanceMeters = NAN;
        double minimumViewAngleRadians = NAN;
        double maximumViewAngleRadians = NAN;
        double inPlaceTurnLeftRadians = 0;
        double inPlaceTurnRightRadians = 0;
        double startRmsPixels = NAN;
        double finalRmsPixels = NAN;
        bool isCalibrated = false;
        std::string notCalibratedReason;

        /** The check on logs the values were not fitted on: how many folds calibrated the camera alone (tightened its mount), whether
         * their estimates agree, and the reference tags' residuals on each fold with the values the other folds give, and with the start
         * values. */
        size_t validationFoldCount = 0;
        Consistency mountConsistency;
        Consistency timeOffsetConsistency;
        /** How far the reported mount is from the folds' combination, as a chi-square in the combination's covariance. */
        double reportedMountChiSquare = 0;
        double heldOutRmsPixels = NAN;
        double startHeldOutRmsPixels = NAN;
        bool isConfirmed = false;
        std::string confirmation;
    };

    struct CamerasCalibrationResult {
        int trustedTagID = 0;
        gtsam::Pose3 trustedTagPose;
        /** How many held tags the cameras were calibrated against instead of the trusted tag, or 0. */
        size_t heldTagCount = 0;
        std::map<int, CameraCalibration> cameras;
        /** The other tags, as the solve placed them relative to the trusted tag. */
        std::map<int, gtsam::Pose3> otherTags;
        std::vector<std::string> usedSegments;
        /** Segments left out, with the reason. */
        std::vector<std::string> excludedSegments;
        std::vector<std::string> warnings;
        /** The priors the estimation used, as the --priors fields name them. */
        nlohmann::json priors;
        /** What the result was checked on (empty when it was not), and whether every calibrated camera was confirmed. */
        std::string validation;
        bool isConfirmed = false;
        std::string confirmation;
    };

    /**
     * Calibrates the camera mounts and time offsets (and optionally the intrinsics) against one trusted tag: the mounts, then the time
     * offsets with the mounts fixed, then a joint solve. Each stage is kept, per camera, only if the trusted tag's residuals improved and
     * the data tightened the quantity.
     *
     * Then the result is checked on logs it was not fitted on. Each fold (a segment, or a half of the only one) is calibrated alone, from the
     * start values, in the last stage's way. A camera is confirmed when at least two folds calibrate it, their estimates agree within their
     * uncertainties, and each fold, run with the values the other folds give, fits the reference tags at least as well as with the start
     * values.
     *
     * @param segments     the segments, with their start configs (the robot's values, with earlier results applied)
     * @param startConfigs one config per segment
     * @param log          where progress goes
     */
    std::optional<CamerasCalibrationResult> calibrateCameras(const std::vector<LogSegment> &segments,
                                                             const std::vector<LocalizerConfig> &startConfigs, const CamerasOptions &options,
                                                             const CalibrationSettings &settings, std::ostream &log, std::string &errorMessage);

    /**
     * @param unconfirmedReason why no camera is confirmed, when the cameras were checked together with something else
     * @return each calibrated camera's values as Java lines for the library's CameraConfig: the mount as the WPILib Transform3d robot code
     * passes on, and the time offset and the intrinsics only when they were estimated
     */
    std::vector<RobotCode> createRobotCode(const CamerasCalibrationResult &result, const std::string &unconfirmedReason = "");

    /**
     * @param shouldPrintRobotCode whether the report ends with the calibrated values as Java lines, ready to paste into robot code
     * @param unconfirmedReason    why the cameras are not confirmed, when they were checked together with something else: the Java lines
     *                             say it
     * @return the result as the report's text
     */
    std::string formatCamerasReport(const CamerasCalibrationResult &result, bool shouldPrintRobotCode = true,
                                    const std::string &unconfirmedReason = "");

    /**
     * @return the result as cameras.json, which --apply reads
     */
    nlohmann::json toJson(const CamerasCalibrationResult &result);
}
