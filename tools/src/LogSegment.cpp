#include "LogSegment.h"

#include "gtsamlocalizer/BatchFile.h"
#include "gtsamlocalizer/WireFormat.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>

namespace gtsamlocalizer::tools {
    namespace {
        std::string createSegmentName(const std::string &path, size_t segmentIndex) {
            const size_t separator = path.find_last_of("/\\");
            const std::string fileName = separator == std::string::npos ? path : path.substr(separator + 1);
            return fileName + "#" + std::to_string(segmentIndex + 1);
        }
    }

    std::optional<LoadedFile> loadBatchFile(const std::string &path, std::string &errorMessage) {
        std::ifstream file(path, std::ios::binary);
        if (!file) {
            errorMessage = "Cannot open " + path;
            return std::nullopt;
        }
        const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
        std::string decodeError;
        const std::optional<BatchFile::Contents> contents = BatchFile::decode(bytes.data(), bytes.size(), decodeError);
        if (!contents.has_value()) {
            errorMessage = path + " is not a batch file this tool reads: " + decodeError;
            return std::nullopt;
        }

        LoadedFile loadedFile;
        if (contents->isCutOff)
            loadedFile.warnings.push_back(path + " ends in the middle of an entry, which was left out");
        for (size_t messageIndex = 0; messageIndex < contents->messages.size(); messageIndex++) {
            const std::vector<uint8_t> &message = contents->messages[messageIndex];
            const std::optional<WireFormat::MessageType> type = WireFormat::readMessageType(message.data(), message.size());
            std::string messageError;
            const auto refuse = [&](const std::string &reason) {
                errorMessage = path + ": entry " + std::to_string(messageIndex + 1) + " " + reason;
                return std::nullopt;
            };
            if (!type.has_value())
                return refuse("is not a message of a format version this tool reads");

            if (type.value() == WireFormat::MessageType::CONFIG) {
                const std::optional<LocalizerConfig> config = WireFormat::decodeConfig(message.data(), message.size(), messageError);
                if (!config.has_value())
                    return refuse("is not a valid config: " + messageError);
                LogSegment segment;
                segment.libraryVersion = contents->libraryVersion;
                segment.config = config.value();
                loadedFile.segments.push_back(std::move(segment));
                continue;
            }
            if (loadedFile.segments.empty())
                return refuse("comes before any config");
            LogSegment &segment = loadedFile.segments.back();
            if (type.value() == WireFormat::MessageType::MAP) {
                const std::optional<std::string> mapText = WireFormat::decodeMap(message.data(), message.size(), messageError);
                if (!mapText.has_value())
                    return refuse("is not a valid map: " + messageError);
                segment.mapText = mapText.value();
            } else if (type.value() == WireFormat::MessageType::BATCH) {
                std::optional<CycleBatch> batch = WireFormat::decodeBatch(message.data(), message.size(), messageError);
                if (!batch.has_value())
                    return refuse("is not a valid batch: " + messageError);
                segment.batches.push_back(std::move(batch.value()));
            } else {
                return refuse("is a result, which batch files do not hold");
            }
        }
        for (size_t segmentIndex = 0; segmentIndex < loadedFile.segments.size(); segmentIndex++)
            loadedFile.segments[segmentIndex].name = createSegmentName(path, segmentIndex);
        if (loadedFile.segments.empty())
            loadedFile.warnings.push_back(path + " holds no localizer");
        return loadedFile;
    }

    double estimateTagDistanceMeters(const TagObservation &tag, double focalLengthPixels, double tagSizeMeters) {
        double longestEdgePixels = 0;
        for (int corner = 0; corner < 4; corner++) {
            const int nextCorner = (corner + 1) % 4;
            longestEdgePixels = std::max(longestEdgePixels, std::hypot(tag.cornersPixels[nextCorner * 2] - tag.cornersPixels[corner * 2],
                                                                       tag.cornersPixels[nextCorner * 2 + 1] - tag.cornersPixels[corner * 2 + 1]));
        }
        return focalLengthPixels * tagSizeMeters / longestEdgePixels;
    }

    int removeFarTags(LogSegment &segment, double maximumDistanceMeters) {
        int removedTagCount = 0;
        for (CycleBatch &batch : segment.batches) {
            for (TagFrame &frame : batch.tagFrames) {
                const auto camera = segment.config.cameras.find(frame.cameraID);
                if (camera == segment.config.cameras.end())
                    continue;
                const double focalLengthPixels = (camera->second.intrinsics(0) + camera->second.intrinsics(1)) / 2;
                const auto isTooFar = [&](const TagObservation &tag) {
                    const auto tagConfig = segment.config.tags.find(tag.tagID);
                    return tagConfig != segment.config.tags.end() &&
                           estimateTagDistanceMeters(tag, focalLengthPixels, tagConfig->second.sizeMeters) > maximumDistanceMeters;
                };
                const size_t tagCount = frame.tags.size();
                frame.tags.erase(std::remove_if(frame.tags.begin(), frame.tags.end(), isTooFar), frame.tags.end());
                removedTagCount += static_cast<int>(tagCount - frame.tags.size());
            }
            batch.tagFrames.erase(std::remove_if(batch.tagFrames.begin(), batch.tagFrames.end(), [](const TagFrame &frame) {
                return frame.tags.empty();
            }), batch.tagFrames.end());
        }
        return removedTagCount;
    }
}
