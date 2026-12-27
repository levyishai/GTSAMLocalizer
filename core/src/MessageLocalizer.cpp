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
                                                               const std::vector<uint8_t> &mapMessage) {
        try {
            std::string errorMessage;
            const std::optional<LocalizerConfig> config = WireFormat::decodeConfig(configMessage.data(), configMessage.size(), errorMessage);
            if (!config.has_value())
                return nullptr;
            std::unique_ptr<MessageLocalizer> messageLocalizer(new MessageLocalizer());
            const std::optional<MapState> map = readMap(mapMessage, messageLocalizer->warnings);
            messageLocalizer->localizer = std::make_unique<Localizer>(config.value(), map);
            messageLocalizer->startMap = messageLocalizer->localizer->exportMap();
            messageLocalizer->fieldLengthMeters = config->fieldLengthMeters;
            messageLocalizer->fieldWidthMeters = config->fieldWidthMeters;
            for (const std::string &warning : messageLocalizer->localizer->getConfigWarnings())
                messageLocalizer->warnings.push_back(warning);
            return messageLocalizer;
        } catch (...) {
            return nullptr;
        }
    }

    std::vector<uint8_t> MessageLocalizer::process(const std::vector<uint8_t> &batchMessage) {
        try {
            std::string errorMessage;
            const std::optional<CycleBatch> batch = WireFormat::decodeBatch(batchMessage.data(), batchMessage.size(), errorMessage);
            if (!batch.has_value())
                return createFaultResult(0, "The batch could not be read: " + errorMessage);
            if (isNativeFaulted)
                return createFaultResult(batch->cycleID, nativeFaultMessage);
            try {
                if (shouldFailNextProcess) {
                    shouldFailNextProcess = false;
                    throw std::runtime_error("An injected fault");
                }
                return WireFormat::encodeResult(localizer->process(batch.value()));
            } catch (const std::exception &exception) {
                isNativeFaulted = true;
                nativeFaultMessage = std::string("The native code failed: ") + exception.what();
            } catch (...) {
                isNativeFaulted = true;
                nativeFaultMessage = "The native code failed";
            }
            return createFaultResult(batch->cycleID, nativeFaultMessage);
        } catch (...) {
            try {
                return createFaultResult(0, "The native code failed");
            } catch (...) {
                return {};
            }
        }
    }

    bool MessageLocalizer::isFaulted() const {
        return isNativeFaulted || localizer->isFaulted();
    }

    std::string MessageLocalizer::exportMap() const {
        try {
            return isFaulted() ? std::string() : MapFile::serialize(localizer->exportMap());
        } catch (...) {
            return {};
        }
    }

    std::string MessageLocalizer::exportLayoutJson() const {
        try {
            return isFaulted() ? std::string() : MapFile::exportLayoutJson(localizer->exportMap(), fieldLengthMeters, fieldWidthMeters);
        } catch (...) {
            return {};
        }
    }

    std::string MessageLocalizer::exportCalibrationJson() const {
        try {
            return isFaulted() ? std::string() : MapFile::exportCalibrationJson(localizer->exportMap(), startMap);
        } catch (...) {
            return {};
        }
    }

    std::vector<uint8_t> MessageLocalizer::createEstimationReport() const {
        try {
            CycleResult result;
            result.estimationReport = isNativeFaulted ? EstimationReport{} : localizer->createEstimationReport();
            return WireFormat::encodeResult(result);
        } catch (...) {
            return {};
        }
    }

    std::string MessageLocalizer::getWarnings() const {
        std::string text;
        for (const std::string &warning : warnings)
            text += (text.empty() ? "" : "\n") + warning;
        return text;
    }

    void MessageLocalizer::injectNativeFault() {
        shouldFailNextProcess = true;
    }
}
