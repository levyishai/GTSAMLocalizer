#include "OdometryRebuild.h"

#include "gtsamlocalizer/SwerveOdometryStepBuilder.h"

#include <array>

namespace gtsamlocalizer::tools {
    namespace {
        /** @return the index of the field in OdometryStepConfig's values, or nothing if the config has no such field */
        std::optional<size_t> findFieldIndex(const std::string &name) {
            const std::array<const char *, OdometryStepConfig::FIELD_COUNT> &names = OdometryStepConfig::getFieldNames();
            for (size_t i = 0; i < names.size(); i++)
                if (name == names[i])
                    return i;
            return std::nullopt;
        }
    }

    bool applyOdometryStepOverrides(const nlohmann::json &json, OdometryStepConfig &config, std::string &errorMessage) {
        if (!json.is_object()) {
            errorMessage = std::string(ODOMETRY_STEPS_FIELD) + " must be a JSON object";
            return false;
        }
        std::array<double, OdometryStepConfig::FIELD_COUNT> values = config.toValues();
        for (const auto &[name, value] : json.items()) {
            const std::optional<size_t> fieldIndex = findFieldIndex(name);
            const std::string path = std::string(ODOMETRY_STEPS_FIELD) + "." + name;
            if (!fieldIndex.has_value()) {
                errorMessage = "OdometryStepConfig has no field " + name + " (" + path + ")";
                return false;
            }
            if (OdometryStepConfig::isFlag(fieldIndex.value())) {
                if (!value.is_boolean()) {
                    errorMessage = path + " must be true or false";
                    return false;
                }
                values[fieldIndex.value()] = value.get<bool>() ? 1 : 0;
            } else {
                if (!value.is_number()) {
                    errorMessage = path + " must be a number";
                    return false;
                }
                values[fieldIndex.value()] = value.get<double>();
            }
        }
        const OdometryStepConfig changed = OdometryStepConfig::fromValues(values);
        if (!changed.isValid(errorMessage))
            return false;
        config = changed;
        return true;
    }

    std::optional<OdometryStepConfig> readOdometryStepConfig(const std::optional<nlohmann::json> &priorOverrides, std::string &errorMessage) {
        OdometryStepConfig config;
        if (priorOverrides.has_value() && priorOverrides->is_object() && priorOverrides->contains(ODOMETRY_STEPS_FIELD) &&
            !applyOdometryStepOverrides(priorOverrides->at(ODOMETRY_STEPS_FIELD), config, errorMessage))
            return std::nullopt;
        return config;
    }

    std::optional<OdometryRebuildSummary> rebuildOdometry(LogSegment &segment, const OdometryStepConfig &config, std::string &errorMessage) {
        if (segment.config.swerveModuleLocations.empty()) {
            errorMessage = segment.name + ": its config has no swerve module locations (GTSAMLocalizerConfig.swerveModuleLocations), which " +
                           "building the odometry steps again needs";
            return std::nullopt;
        }
        SwerveOdometryStepBuilder builder(segment.config.swerveModuleLocations, config);
        OdometryRebuildSummary summary;
        // A step that cannot be built again is left as it is, so a segment none of whose steps can be is unchanged.
        for (CycleBatch &batch : segment.batches) {
            for (OdometryStep &step : batch.odometry) {
                if (builder.rebuildStep(step))
                    summary.rebuiltStepCount++;
                else
                    summary.keptStepCount++;
            }
        }
        if (summary.rebuiltStepCount == 0) {
            errorMessage = segment.name + ": none of its odometry steps carries the readings of " +
                           std::to_string(segment.config.swerveModuleLocations.size()) + " modules, which building the steps again needs " +
                           "(GTSAMOdometryStepBuilder records them, unless its config's shouldRecordModuleReadings is off)";
            return std::nullopt;
        }
        return summary;
    }

    std::string describeRebuild(const LogSegment &segment, const OdometryRebuildSummary &summary) {
        std::string description = segment.name + ": " + std::to_string(summary.rebuiltStepCount) +
                                  " odometry steps built again from their module readings";
        if (summary.keptStepCount > 0)
            description += ", " + std::to_string(summary.keptStepCount) + " without readings kept as logged";
        return description;
    }
}
