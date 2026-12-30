#include "gtsamlocalizer/MapFile.h"

#include <Eigen/Cholesky>

#include <charconv>
#include <cmath>
#include <locale>
#include <sstream>
#include <vector>

namespace gtsamlocalizer {
    namespace {
        const char *const HEADER = "GTSAMLocalizer map";
        /** A quantity counts as tightened when some standard deviation fell below this fraction of its prior's. */
        constexpr double TIGHTENED_RATIO = 0.5;

        /**
         * @return the number in its shortest form that reads back exactly, independent of the locale
         */
        std::string formatNumber(double value) {
            char buffer[64];
            const std::to_chars_result result = std::to_chars(buffer, buffer + sizeof(buffer), value);
            return std::string(buffer, result.ptr);
        }

        std::string formatJsonNumber(double value) {
            return std::isfinite(value) ? formatNumber(value) : "null";
        }

#if !defined(__cpp_lib_to_chars)
        /**
         * Reads a whole token as a decimal number where the standard library has no std::from_chars for a double (Apple's): the
         * classic locale's stream reads the same numbers, once the forms only it accepts (a leading plus sign, hexadecimal, names
         * such as inf) are ruled out.
         */
        bool readDecimalNumber(const std::string &token, double &value) {
            if (token.empty() || token.front() == '+' || token.find_first_not_of("0123456789+-.eE") != std::string::npos)
                return false;
            std::istringstream stream(token);
            stream.imbue(std::locale::classic());
            stream >> value;
            return !stream.fail() && stream.peek() == std::char_traits<char>::eof();
        }
#endif

        std::optional<double> parseNumber(const std::string &token) {
            double value = 0;
#if defined(__cpp_lib_to_chars)
            const std::from_chars_result result = std::from_chars(token.data(), token.data() + token.size(), value);
            const bool isRead = result.ec == std::errc() && result.ptr == token.data() + token.size();
#else
            const bool isRead = readDecimalNumber(token, value);
#endif
            if (!isRead || !std::isfinite(value))
                return std::nullopt;
            return value;
        }

        std::optional<int> parseInteger(const std::string &token) {
            int value = 0;
            const std::from_chars_result result = std::from_chars(token.data(), token.data() + token.size(), value);
            if (result.ec != std::errc() || result.ptr != token.data() + token.size())
                return std::nullopt;
            return value;
        }

        const char *toWord(QuantityKind kind) {
            switch (kind) {
                case QuantityKind::TAG_POSE:
                    return "tag";
                case QuantityKind::CAMERA_MOUNT:
                    return "mount";
                case QuantityKind::CAMERA_INTRINSICS:
                    return "intrinsics";
                case QuantityKind::CAMERA_TIME_OFFSET:
                    return "timeOffset";
                default:
                    return "odometryScale";
            }
        }

        std::optional<QuantityKind> parseKind(const std::string &word) {
            for (const QuantityKind kind : {QuantityKind::TAG_POSE, QuantityKind::CAMERA_MOUNT, QuantityKind::CAMERA_INTRINSICS,
                                            QuantityKind::CAMERA_TIME_OFFSET, QuantityKind::ODOMETRY_SCALE})
                if (word == toWord(kind))
                    return kind;
            return std::nullopt;
        }

        std::string formatPose(const gtsam::Pose3 &pose) {
            const gtsam::Quaternion quaternion = pose.rotation().toQuaternion();
            return formatNumber(pose.x()) + " " + formatNumber(pose.y()) + " " + formatNumber(pose.z()) + " " + formatNumber(quaternion.w()) + " " +
                   formatNumber(quaternion.x()) + " " + formatNumber(quaternion.y()) + " " + formatNumber(quaternion.z());
        }

        /**
         * Reads the line's numbers from the given token on.
         */
        std::optional<std::vector<double>> parseNumbers(const std::vector<std::string> &tokens, size_t firstToken, size_t count) {
            if (tokens.size() != firstToken + count)
                return std::nullopt;
            std::vector<double> numbers;
            for (size_t i = firstToken; i < tokens.size(); i++) {
                const std::optional<double> number = parseNumber(tokens[i]);
                if (!number.has_value())
                    return std::nullopt;
                numbers.push_back(number.value());
            }
            return numbers;
        }

        /**
         * @return the pose from {x, y, z, qw, qx, qy, qz}, or nothing if the quaternion is not a unit quaternion
         */
        std::optional<gtsam::Pose3> createPose(const std::vector<double> &numbers, size_t first) {
            const Eigen::Quaterniond quaternion(numbers[first + 3], numbers[first + 4], numbers[first + 5], numbers[first + 6]);
            if (!(std::abs(quaternion.norm() - 1) < 1e-6))
                return std::nullopt;
            return gtsam::Pose3(gtsam::Rot3(quaternion.normalized()), gtsam::Point3(numbers[first], numbers[first + 1], numbers[first + 2]));
        }

        std::vector<std::string> splitWords(const std::string &line) {
            std::istringstream stream(line);
            std::vector<std::string> words;
            std::string word;
            while (stream >> word)
                words.push_back(word);
            return words;
        }

        template<typename Enum>
        std::optional<Enum> parseEnum(const std::string &word, std::initializer_list<std::pair<const char *, Enum>> names) {
            for (const auto &[name, value] : names)
                if (word == name)
                    return value;
            return std::nullopt;
        }

        std::string formatPoseJson(const gtsam::Pose3 &pose) {
            return "{\"x\": " + formatJsonNumber(pose.x()) + ", \"y\": " + formatJsonNumber(pose.y()) + ", \"z\": " + formatJsonNumber(pose.z()) +
                   ", \"roll\": " + formatJsonNumber(pose.rotation().roll()) + ", \"pitch\": " + formatJsonNumber(pose.rotation().pitch()) +
                   ", \"yaw\": " + formatJsonNumber(pose.rotation().yaw()) + "}";
        }

        std::string formatArrayJson(const double *values, int count) {
            std::string text = "[";
            for (int i = 0; i < count; i++)
                text += (i == 0 ? "" : ", ") + formatJsonNumber(values[i]);
            return text + "]";
        }

        /**
         * The estimate part of a quantity's JSON: whether it was estimated, and if so its standard deviations and whether the data tightened it.
         */
        std::string formatEstimationJson(const MapState &map, QuantityKind kind, int id) {
            int offset = 0;
            for (const auto &[estimatedKind, estimatedID] : map.estimatedQuantities) {
                const int dimension = MapState::getDimension(estimatedKind);
                if (estimatedKind == kind && estimatedID == id) {
                    std::vector<double> standardDeviations;
                    bool isTightened = false;
                    for (int i = offset; i < offset + dimension; i++) {
                        standardDeviations.push_back(std::sqrt(std::max(map.covariance(i, i), 0.0)));
                        isTightened = isTightened || standardDeviations.back() < TIGHTENED_RATIO * map.priorStandardDeviations(i);
                    }
                    return "\"estimated\": true, \"standardDeviations\": " + formatArrayJson(standardDeviations.data(), dimension) +
                           ", \"tightened\": " + (isTightened ? "true" : "false");
                }
                offset += dimension;
            }
            return "\"estimated\": false";
        }

        std::string formatIntrinsicsJson(const CameraModel::Intrinsics &intrinsics) {
            const double cameraMatrix[] = {intrinsics[0], 0, intrinsics[2], 0, intrinsics[1], intrinsics[3], 0, 0, 1};
            return "{\"cameraMatrix\": " + formatArrayJson(cameraMatrix, 9) + ", \"distortionCoefficients\": " +
                   formatArrayJson(intrinsics.data() + 4, 8) + "}";
        }
    }

    std::string MapFile::serialize(const MapState &map) {
        std::ostringstream text;
        text.imbue(std::locale::classic());
        text << HEADER << "\n";
        text << "version " << FORMAT_VERSION << "\n";
        text << "time " << formatNumber(map.startTimeSeconds) << " " << formatNumber(map.endTimeSeconds) << "\n";
        const TagEstimationConfig &tagEstimation = map.tagEstimation;
        // The file's word stays ESTIMATE, so maps saved by the pre-releases load.
        text << "tagEstimation " << (tagEstimation.mode == EstimationMode::ESTIMATED ? "ESTIMATE" : "FIXED") << " "
             << (tagEstimation.gauge == TagGauge::REFERENCE_TAG ? "REFERENCE_TAG" : "AVERAGE") << " " << tagEstimation.referenceTagID << " "
             << (tagEstimation.referenceTagHold == ReferenceTagHold::PLANAR_POSE ? "PLANAR_POSE" : "FULL_POSE") << " "
             << formatNumber(tagEstimation.priorPositionStandardDeviationMeters) << " " << formatNumber(tagEstimation.priorAngleStandardDeviationRadians)
             << " " << formatNumber(tagEstimation.referenceTagHoldStandardDeviation) << "\n";
        text << "odometryScale " << formatNumber(map.odometryScale) << "\n";
        for (const auto &[tagID, tag] : map.tags)
            text << "tag " << tagID << " " << formatNumber(tag.sizeMeters) << " " << formatPose(tag.fieldToTag) << "\n";
        for (const auto &[cameraID, camera] : map.cameras) {
            text << "camera " << cameraID << " " << formatPose(camera.robotToCamera);
            for (int i = 0; i < CameraModel::INTRINSICS_DIMENSION; i++)
                text << " " << formatNumber(camera.intrinsics[i]);
            text << " " << formatNumber(camera.timeOffsetSeconds) << "\n";
        }

        int offset = 0;
        for (const auto &[kind, id] : map.estimatedQuantities) {
            text << "estimated " << toWord(kind) << " " << id;
            for (int i = 0; i < MapState::getDimension(kind); i++)
                text << " " << formatNumber(map.priorStandardDeviations(offset + i));
            text << "\n";
            offset += MapState::getDimension(kind);
        }
        // The covariance is symmetric, so each row is written from its diagonal on.
        text << "covariance " << map.covariance.rows() << "\n";
        for (Eigen::Index row = 0; row < map.covariance.rows(); row++) {
            for (Eigen::Index column = row; column < map.covariance.cols(); column++)
                text << (column == row ? "" : " ") << formatNumber(map.covariance(row, column));
            text << "\n";
        }
        text << "end\n";
        return text.str();
    }

    std::optional<MapState> MapFile::parse(const std::string &text, std::string &errorMessage) {
        try {
            return parseLines(text, errorMessage);
        } catch (const std::exception &exception) {
            errorMessage = std::string("the map could not be read: ") + exception.what();
        } catch (...) {
            errorMessage = "the map could not be read";
        }
        return std::nullopt;
    }

    std::optional<MapState> MapFile::parseLines(const std::string &text, std::string &errorMessage) {
        std::istringstream stream(text);
        std::string line;
        int lineNumber = 0;
        const auto fail = [&errorMessage, &lineNumber](const std::string &reason) -> std::optional<MapState> {
            errorMessage = "line " + std::to_string(lineNumber) + ": " + reason;
            return std::nullopt;
        };
        // A map checked out with Windows line ends still reads.
        const auto readLine = [&stream, &line, &lineNumber]() {
            lineNumber++;
            if (!std::getline(stream, line))
                return false;
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            return true;
        };

        if (!readLine() || line != HEADER)
            return fail("not a map file");
        if (!readLine() || line != "version " + std::to_string(FORMAT_VERSION))
            return fail("not map version " + std::to_string(FORMAT_VERSION));

        MapState map;
        std::vector<double> priorStandardDeviations;
        bool hasEnded = false;
        while (!hasEnded && readLine()) {
            const std::vector<std::string> words = splitWords(line);
            if (words.empty())
                continue;
            const std::string &type = words[0];
            if (type == "time") {
                const std::optional<std::vector<double>> numbers = parseNumbers(words, 1, 2);
                if (!numbers.has_value())
                    return fail("bad time line");
                map.startTimeSeconds = numbers->at(0);
                map.endTimeSeconds = numbers->at(1);
            } else if (type == "tagEstimation") {
                if (words.size() != 8)
                    return fail("bad tag estimation line");
                const auto mode = parseEnum<EstimationMode>(words[1], {{"FIXED", EstimationMode::FIXED}, {"ESTIMATE", EstimationMode::ESTIMATED}});
                const auto gauge = parseEnum<TagGauge>(words[2], {{"AVERAGE", TagGauge::AVERAGE}, {"REFERENCE_TAG", TagGauge::REFERENCE_TAG}});
                const std::optional<int> referenceTagID = parseInteger(words[3]);
                const auto hold = parseEnum<ReferenceTagHold>(words[4], {{"FULL_POSE", ReferenceTagHold::FULL_POSE},
                                                                         {"PLANAR_POSE", ReferenceTagHold::PLANAR_POSE}});
                const std::optional<std::vector<double>> numbers = parseNumbers(words, 5, 3);
                if (!mode || !gauge || !referenceTagID || !hold || !numbers)
                    return fail("bad tag estimation line");
                map.tagEstimation = {mode.value(), gauge.value(), referenceTagID.value(), hold.value(), numbers->at(0), numbers->at(1), numbers->at(2)};
            } else if (type == "odometryScale") {
                const std::optional<std::vector<double>> numbers = parseNumbers(words, 1, 1);
                if (!numbers.has_value() || !(numbers->at(0) > 0))
                    return fail("bad odometry scale line");
                map.odometryScale = numbers->at(0);
            } else if (type == "tag") {
                const std::optional<int> tagID = words.size() > 1 ? parseInteger(words[1]) : std::nullopt;
                const std::optional<std::vector<double>> numbers = parseNumbers(words, 2, 8);
                if (!tagID.has_value() || tagID.value() < 0 || !numbers.has_value() || !(numbers->at(0) > 0) || map.tags.count(tagID.value()) > 0)
                    return fail("bad tag line");
                const std::optional<gtsam::Pose3> fieldToTag = createPose(numbers.value(), 1);
                if (!fieldToTag.has_value())
                    return fail("bad tag rotation");
                map.tags[tagID.value()] = {fieldToTag.value(), numbers->at(0)};
            } else if (type == "camera") {
                const std::optional<int> cameraID = words.size() > 1 ? parseInteger(words[1]) : std::nullopt;
                const std::optional<std::vector<double>> numbers = parseNumbers(words, 2, 7 + CameraModel::INTRINSICS_DIMENSION + 1);
                if (!cameraID.has_value() || cameraID.value() < 0 || !numbers.has_value() || map.cameras.count(cameraID.value()) > 0)
                    return fail("bad camera line");
                const std::optional<gtsam::Pose3> robotToCamera = createPose(numbers.value(), 0);
                if (!robotToCamera.has_value())
                    return fail("bad camera rotation");
                MapState::Camera &camera = map.cameras[cameraID.value()];
                camera.robotToCamera = robotToCamera.value();
                for (int i = 0; i < CameraModel::INTRINSICS_DIMENSION; i++)
                    camera.intrinsics[i] = numbers->at(7 + i);
                camera.timeOffsetSeconds = numbers->back();
            } else if (type == "estimated") {
                const std::optional<QuantityKind> kind = words.size() > 2 ? parseKind(words[1]) : std::nullopt;
                const std::optional<int> id = words.size() > 2 ? parseInteger(words[2]) : std::nullopt;
                if (!kind.has_value() || !id.has_value() || id.value() < 0)
                    return fail("bad estimated quantity line");
                if (static_cast<int>(priorStandardDeviations.size()) + MapState::getDimension(kind.value()) > MapState::MAXIMUM_ESTIMATED_DIMENSION)
                    return fail("too many estimated quantities");
                const std::optional<std::vector<double>> numbers = parseNumbers(words, 3, MapState::getDimension(kind.value()));
                if (!numbers.has_value())
                    return fail("bad estimated quantity line");
                for (const double standardDeviation : numbers.value())
                    if (!(standardDeviation > 0))
                        return fail("a prior standard deviation is not positive");
                map.estimatedQuantities.emplace_back(kind.value(), id.value());
                priorStandardDeviations.insert(priorStandardDeviations.end(), numbers->begin(), numbers->end());
            } else if (type == "covariance") {
                const std::optional<int> size = words.size() == 2 ? parseInteger(words[1]) : std::nullopt;
                if (!size.has_value() || size.value() != static_cast<int>(priorStandardDeviations.size()))
                    return fail("the covariance size does not match the estimated quantities");
                map.covariance = gtsam::Matrix::Zero(size.value(), size.value());
                for (int row = 0; row < size.value(); row++) {
                    if (!readLine())
                        return fail("the covariance ends early");
                    const std::optional<std::vector<double>> numbers = parseNumbers(splitWords(line), 0, size.value() - row);
                    if (!numbers.has_value())
                        return fail("bad covariance row");
                    for (int column = row; column < size.value(); column++)
                        map.covariance(row, column) = map.covariance(column, row) = numbers->at(column - row);
                }
            } else if (type == "end") {
                hasEnded = true;
            } else {
                return fail("unknown line type \"" + type + "\"");
            }
        }
        if (!hasEnded)
            return fail("the map ends without its end line");

        map.priorStandardDeviations = Eigen::Map<const gtsam::Vector>(priorStandardDeviations.data(), static_cast<Eigen::Index>(priorStandardDeviations.size()));
        const std::string mapError = map.findError();
        if (!mapError.empty())
            return fail(mapError);
        return map;
    }

    std::string MapFile::exportLayoutJson(const MapState &map, double fieldLengthMeters, double fieldWidthMeters, const gtsam::Pose2 &fieldCenter) {
        std::string json = "{\n  \"name\": \"Learned by GTSAMLocalizer\",\n  \"season\": \"\",\n  \"game\": \"\",\n  \"program\": \"frc\",\n"
                           "  \"field-dimensions\": {\"length\": " + formatJsonNumber(fieldLengthMeters) + ", \"width\": " +
                           formatJsonNumber(fieldWidthMeters) + "},\n  \"field-tags\": [\n";
        bool isFirst = true;
        for (const auto &[tagID, tag] : map.tags) {
            // Nothing is computed when the map's coordinates are the layout's, so its numbers are written exactly.
            const gtsam::Pose3 centerToTag = fieldCenter.equals(gtsam::Pose2(), 0) ? tag.fieldToTag : gtsam::Pose3(fieldCenter).between(tag.fieldToTag);
            const gtsam::Quaternion quaternion = centerToTag.rotation().toQuaternion();
            json += std::string(isFirst ? "" : ",\n") + "    {\"ID\": " + std::to_string(tagID) + ", \"pose\": {\"translation\": {\"x\": " +
                    formatJsonNumber(centerToTag.x()) + ", \"y\": " + formatJsonNumber(centerToTag.y()) + ", \"z\": " +
                    formatJsonNumber(centerToTag.z()) + "}, \"rotation\": {\"quaternion\": {\"W\": " + formatJsonNumber(quaternion.w()) +
                    ", \"X\": " + formatJsonNumber(quaternion.x()) + ", \"Y\": " + formatJsonNumber(quaternion.y()) + ", \"Z\": " +
                    formatJsonNumber(quaternion.z()) + "}}}}";
            isFirst = false;
        }
        json += "\n  ]\n}\n";
        return json;
    }

    std::string MapFile::exportCalibrationJson(const MapState &map, const MapState &startMap) {
        if (!map.findError().empty())
            return "";
        std::string json = "{\n  \"timeRangeSeconds\": [" + formatJsonNumber(map.startTimeSeconds) + ", " + formatJsonNumber(map.endTimeSeconds) + "],\n";
        json += "  \"cameras\": [";
        bool isFirst = true;
        for (const auto &[cameraID, camera] : map.cameras) {
            const auto startEntry = startMap.cameras.find(cameraID);
            const MapState::Camera &start = startEntry != startMap.cameras.end() ? startEntry->second : camera;
            json += std::string(isFirst ? "\n" : ",\n") + "    {\"id\": " + std::to_string(cameraID) + ",\n";
            json += "      \"robotToCamera\": {\"value\": " + formatPoseJson(camera.robotToCamera) + ", \"start\": " + formatPoseJson(start.robotToCamera) +
                    ", " + formatEstimationJson(map, QuantityKind::CAMERA_MOUNT, cameraID) + "},\n";
            json += "      \"intrinsics\": {\"value\": " + formatIntrinsicsJson(camera.intrinsics) + ", \"start\": " + formatIntrinsicsJson(start.intrinsics) +
                    ", " + formatEstimationJson(map, QuantityKind::CAMERA_INTRINSICS, cameraID) + "},\n";
            json += "      \"timeOffsetSeconds\": {\"value\": " + formatJsonNumber(camera.timeOffsetSeconds) + ", \"start\": " +
                    formatJsonNumber(start.timeOffsetSeconds) + ", " + formatEstimationJson(map, QuantityKind::CAMERA_TIME_OFFSET, cameraID) + "}}";
            isFirst = false;
        }
        json += "\n  ],\n";
        json += "  \"odometryScale\": {\"value\": " + formatJsonNumber(map.odometryScale) + ", \"start\": " + formatJsonNumber(startMap.odometryScale) +
                ", " + formatEstimationJson(map, QuantityKind::ODOMETRY_SCALE, 0) + "},\n";
        json += "  \"tags\": [";
        isFirst = true;
        for (const auto &[tagID, tag] : map.tags) {
            const auto startEntry = startMap.tags.find(tagID);
            const gtsam::Pose3 &start = startEntry != startMap.tags.end() ? startEntry->second.fieldToTag : tag.fieldToTag;
            json += std::string(isFirst ? "\n" : ",\n") + "    {\"id\": " + std::to_string(tagID) + ", \"value\": " + formatPoseJson(tag.fieldToTag) +
                    ", \"start\": " + formatPoseJson(start) + ", \"shiftFromStartMeters\": " +
                    formatJsonNumber((tag.fieldToTag.translation() - start.translation()).norm()) + ", " +
                    formatEstimationJson(map, QuantityKind::TAG_POSE, tagID) + "}";
            isFirst = false;
        }
        json += "\n  ]\n}\n";
        return json;
    }
}
