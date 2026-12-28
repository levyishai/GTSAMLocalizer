/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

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

    double estimateTagDistanceMeters(const TagObservation &tag, const CameraModel::Intrinsics &intrinsics, double tagSizeMeters) {
        const auto getRay = [&](int corner) {
            return Eigen::Vector3d((tag.cornersPixels[corner * 2] - intrinsics(2)) / intrinsics(0),
                                   (tag.cornersPixels[corner * 2 + 1] - intrinsics(3)) / intrinsics(1), 1).normalized();
        };
        double widestEdgeRadians = 0;
        for (int corner = 0; corner < 4; corner++)
            widestEdgeRadians = std::max(widestEdgeRadians, std::acos(std::clamp(getRay(corner).dot(getRay((corner + 1) % 4)), -1.0, 1.0)));
        return tagSizeMeters / (2 * std::tan(widestEdgeRadians / 2));
    }

    int removeFarTags(LogSegment &segment, double maximumDistanceMeters) {
        int removedTagCount = 0;
        for (CycleBatch &batch : segment.batches) {
            std::vector<TagFrame> keptFrames;
            keptFrames.reserve(batch.tagFrames.size());
            for (TagFrame &frame : batch.tagFrames) {
                const auto camera = segment.config.cameras.find(frame.cameraID);
                if (camera == segment.config.cameras.end()) {
                    keptFrames.push_back(std::move(frame));
                    continue;
                }
                const auto isTooFar = [&](const TagObservation &tag) {
                    const auto tagConfig = segment.config.tags.find(tag.tagID);
                    return tagConfig != segment.config.tags.end() &&
                           estimateTagDistanceMeters(tag, camera->second.intrinsics, tagConfig->second.sizeMeters) > maximumDistanceMeters;
                };
                const size_t tagCount = frame.tags.size();
                frame.tags.erase(std::remove_if(frame.tags.begin(), frame.tags.end(), isTooFar), frame.tags.end());
                if (frame.tags.size() == tagCount) {
                    keptFrames.push_back(std::move(frame));
                    continue;
                }
                removedTagCount += static_cast<int>(tagCount - frame.tags.size());
                // The frame's pose candidate was solved with the far tags, and the localizer checks a candidate against its frame, so it
                // goes too: with the far tags gone from the frame, it would be trusted unchecked.
                batch.poseCandidates.erase(std::remove_if(batch.poseCandidates.begin(), batch.poseCandidates.end(), [&](const PoseCandidate &candidate) {
                    return candidate.cameraID == frame.cameraID && std::abs(candidate.timeSeconds - frame.captureTimeSeconds) < 1e-6;
                }), batch.poseCandidates.end());
                // Only keep frames not emptied by the cutoff (a frame originally logged without tags stayed above via tagCount == 0).
                if (!frame.tags.empty())
                    keptFrames.push_back(std::move(frame));
            }
            batch.tagFrames = std::move(keptFrames);
        }
        return removedTagCount;
    }
}
