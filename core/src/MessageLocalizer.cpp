/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/MessageLocalizer.h"

#include "gtsamlocalizer/MapFile.h"
#include "gtsamlocalizer/WireFormat.h"

#include <optional>
#include <stdexcept>

namespace gtsamlocalizer {
    namespace {
        std::vector<uint8_t> createFaultResult(int64_t cycleID, const std::string &message) {
            CycleResult result;
            result.cycleID = cycleID;
            result.isFaulted = true;
            result.faultMessage = message;
            return WireFormat::encodeResult(result);
        }

        /**
         * @return the saved map to start from, or nothing for no map, or when the map cannot be read, which adds a warning: a missing or
         * corrupt map falls back to the layout in the config
         */
        std::optional<MapState> readMap(const std::vector<uint8_t> &mapMessage, std::vector<std::string> &warnings) {
            if (mapMessage.empty())
                return std::nullopt;
            std::string errorMessage;
            const std::optional<std::string> mapText = WireFormat::decodeMap(mapMessage.data(), mapMessage.size(), errorMessage);
            if (!mapText.has_value()) {
                warnings.push_back("The map message could not be read (" + errorMessage + "), so the config's layout is used");
                return std::nullopt;
            }
            if (mapText->empty())
                return std::nullopt;
            std::optional<MapState> map = MapFile::parse(mapText.value(), errorMessage);
            if (!map.has_value())
                warnings.push_back("The map could not be read (" + errorMessage + "), so the config's layout is used");
            return map;
        }
    }

    std::unique_ptr<MessageLocalizer> MessageLocalizer::create(const std::vector<uint8_t> &configMessage,
                                                               const std::vector<uint8_t> &mapMessage, std::string &errorMessage) {
        try {
            const std::optional<LocalizerConfig> config = WireFormat::decodeConfig(configMessage.data(), configMessage.size(), errorMessage);
            if (!config.has_value())
                return nullptr;
            std::vector<std::string> mapWarnings;
            const std::optional<MapState> map = readMap(mapMessage, mapWarnings);
            return std::unique_ptr<MessageLocalizer>(new MessageLocalizer(config.value(), map, std::move(mapWarnings)));
        } catch (const std::exception &exception) {
            errorMessage = exception.what();
        } catch (...) {
            errorMessage = "An unknown failure";
        }
        return nullptr;
    }

    MessageLocalizer::MessageLocalizer(const LocalizerConfig &config, const std::optional<MapState> &map, std::vector<std::string> mapWarnings)
            : localizer(config, map), startMap(localizer.exportMap()), fieldLengthMeters(config.fieldLengthMeters),
              fieldWidthMeters(config.fieldWidthMeters), warnings(std::move(mapWarnings)) {
        for (const std::string &warning : localizer.getConfigWarnings())
            warnings.push_back(warning);
    }

    std::vector<uint8_t> MessageLocalizer::process(const std::vector<uint8_t> &batchMessage) {
        try {
            std::string errorMessage;
            const std::optional<CycleBatch> batch = WireFormat::decodeBatchWithoutModuleReadings(batchMessage.data(), batchMessage.size(),
                                                                                                 errorMessage);
            if (!batch.has_value())
                return createFaultResult(0, "The batch could not be read: " + errorMessage);
            if (hasSolverThrown)
                return createFaultResult(batch->cycleID, solverFaultMessage);
            try {
                if (shouldFailNextProcess) {
                    shouldFailNextProcess = false;
                    throw std::runtime_error("An injected fault");
                }
                return WireFormat::encodeResult(localizer.process(batch.value()));
            } catch (const std::exception &exception) {
                latchSolverFault(std::string("The solver failed: ") + exception.what());
            } catch (...) {
                latchSolverFault("The solver failed");
            }
            return createFaultResult(batch->cycleID, solverFaultMessage);
        } catch (...) {
            try {
                return createFaultResult(0, "The solver failed");
            } catch (...) {
                return {};
            }
        }
    }

    void MessageLocalizer::latchSolverFault(const std::string &message) {
        hasSolverThrown = true;
        solverFaultMessage = message;
    }

    bool MessageLocalizer::isFaulted() const {
        return hasSolverThrown || localizer.isFaulted();
    }

    std::string MessageLocalizer::exportMap() const {
        try {
            return isFaulted() ? std::string() : MapFile::serialize(localizer.exportMap());
        } catch (...) {
            return {};
        }
    }

    std::string MessageLocalizer::exportLayoutJson() const {
        try {
            return isFaulted() ? std::string() : MapFile::exportLayoutJson(localizer.exportMap(), fieldLengthMeters, fieldWidthMeters);
        } catch (...) {
            return {};
        }
    }

    std::string MessageLocalizer::exportCalibrationJson() const {
        try {
            return isFaulted() ? std::string() : MapFile::exportCalibrationJson(localizer.exportMap(), startMap);
        } catch (...) {
            return {};
        }
    }

    std::vector<uint8_t> MessageLocalizer::createEstimationReport() const {
        try {
            CycleResult result;
            result.estimationReport = isFaulted() ? EstimationReport{} : localizer.createEstimationReport();
            return WireFormat::encodeResult(result);
        } catch (...) {
            return {};
        }
    }

    std::string MessageLocalizer::getWarnings() const {
        try {
            std::string text;
            for (const std::string &warning : warnings)
                text += (text.empty() ? "" : "\n") + warning;
            return text;
        } catch (...) {
            return {};
        }
    }

    void MessageLocalizer::injectFault() {
        shouldFailNextProcess = true;
    }
}
