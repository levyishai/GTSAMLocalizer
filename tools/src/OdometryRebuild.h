#pragma once

#include "LogSegment.h"

#include "gtsamlocalizer/OdometryStepConfig.h"

#include <nlohmann/json.hpp>

#include <optional>
#include <string>

namespace gtsamlocalizer::tools {
    /** The field of a --priors file that holds the step builder's settings, by OdometryStepConfig's field names. */
    constexpr const char *ODOMETRY_STEPS_FIELD = "odometrySteps";

    /**
     * Changes a step builder's config from JSON with OdometryStepConfig's field names, as a --priors file gives them under
     * "odometrySteps":
     * <pre>
     * {"odometrySteps": {"isMidpointSteeringAngleEnabled": true, "moduleSlipRejectionSpeedMetersPerSecond": 0.5}}
     * </pre>
     * Fields the JSON does not have keep their values.
     *
     * @return false with the reason, leaving the config unchanged, if a field is unknown or has the wrong type, or the changed config
     * cannot be used
     */
    bool applyOdometryStepOverrides(const nlohmann::json &json, OdometryStepConfig &config, std::string &errorMessage);

    /**
     * @param priorOverrides a --priors file's JSON, or nothing
     * @return the step builder's config a rebuild uses: the defaults, changed by the file's "odometrySteps" when it has them, or nothing
     * with the reason when they cannot be used
     */
    std::optional<OdometryStepConfig> readOdometryStepConfig(const std::optional<nlohmann::json> &priorOverrides, std::string &errorMessage);

    /** How many of a segment's odometry steps were built again, and how many were kept as logged because they carry no usable readings. */
    struct OdometryRebuildSummary {
        size_t rebuiltStepCount = 0;
        size_t keptStepCount = 0;
    };

    /**
     * Builds every odometry step of the segment again from the raw readings it carries (the gyro's yaw change and each module's drive
     * distance and steering angles), with the swerve module locations of the segment's config and the given settings. A step's times,
     * and its gyro jump and collision flags, stay as logged: the batch file does not hold what decided them. Its standard deviations
     * become the noise formula's with the given settings, since a batch file does not hold the robot code's own values.
     *
     * @return the counts, or nothing with the reason, leaving the segment unchanged, when its config has no swerve module locations or
     * none of its steps carries readings for them
     */
    std::optional<OdometryRebuildSummary> rebuildOdometry(LogSegment &segment, const OdometryStepConfig &config, std::string &errorMessage);

    /** @return a line for the report: how many steps of the segment were built again, and how many were kept */
    std::string describeRebuild(const LogSegment &segment, const OdometryRebuildSummary &summary);
}
