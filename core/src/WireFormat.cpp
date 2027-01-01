#include "gtsamlocalizer/WireFormat.h"

#include <cstring>
#include <exception>
#include <limits>
#include <stdexcept>
#include <utility>

namespace gtsamlocalizer {
    namespace {
        /** The bytes before a message's record: its type, then the format version. */
        constexpr size_t ENVELOPE_SIZE = 3;
        constexpr size_t RECORD_LENGTH_SIZE = 4;
        constexpr size_t DOUBLE_SIZE = 8;
        constexpr size_t INT32_SIZE = 4;
        constexpr size_t COUNT_SIZE = 4;
        constexpr size_t POSE_SIZE = 7 * DOUBLE_SIZE;
        constexpr size_t STANDARD_DEVIATIONS_SIZE = 6 * DOUBLE_SIZE;
        constexpr size_t INTRINSICS_SIZE = CameraModel::INTRINSICS_DIMENSION * DOUBLE_SIZE;
        /** A tag's four corners, two pixel coordinates each. */
        constexpr size_t TAG_CORNERS_SIZE = 8 * DOUBLE_SIZE;
        /** A pose's 6 by 6 covariance. */
        constexpr size_t COVARIANCE_SIZE = 36 * DOUBLE_SIZE;

        /*
         * The smallest size of each kind of list element: its record's length and the fields of format version 1, which every writer writes,
         * since later versions only append. A list's count is bounded by the bytes left divided by its element's smallest size, which keeps
         * what decoding allocates within about ten times the message's size, even for a message of empty records.
         */
        constexpr size_t TAG_CONFIG_SIZE = RECORD_LENGTH_SIZE + INT32_SIZE + POSE_SIZE + DOUBLE_SIZE;
        constexpr size_t CAMERA_CONFIG_SIZE = RECORD_LENGTH_SIZE + INT32_SIZE + POSE_SIZE + 2 * INTRINSICS_SIZE + 3 * DOUBLE_SIZE + 3 +
                                              STANDARD_DEVIATIONS_SIZE;
        constexpr size_t ODOMETRY_STEP_SIZE = RECORD_LENGTH_SIZE + 2 * DOUBLE_SIZE + POSE_SIZE + STANDARD_DEVIATIONS_SIZE;
        /** These two are plain values, not records: a module's x and y, and its distance change and two steering angles. */
        constexpr size_t SWERVE_MODULE_LOCATION_SIZE = 2 * DOUBLE_SIZE;
        constexpr size_t SWERVE_MODULE_READING_SIZE = 3 * DOUBLE_SIZE;
        constexpr size_t POSE_RESET_SIZE = RECORD_LENGTH_SIZE + DOUBLE_SIZE + POSE_SIZE + STANDARD_DEVIATIONS_SIZE;
        constexpr size_t TAG_FRAME_SIZE = RECORD_LENGTH_SIZE + INT32_SIZE + DOUBLE_SIZE + COUNT_SIZE + 1;
        constexpr size_t TAG_OBSERVATION_SIZE = RECORD_LENGTH_SIZE + INT32_SIZE + TAG_CORNERS_SIZE;
        constexpr size_t POSE_CANDIDATE_SIZE = RECORD_LENGTH_SIZE + 2 * INT32_SIZE + 2 * DOUBLE_SIZE + POSE_SIZE;
        constexpr size_t FRAME_REPORT_SIZE = RECORD_LENGTH_SIZE + INT32_SIZE + 4 * DOUBLE_SIZE + 1 + COUNT_SIZE;
        constexpr size_t REINIT_EVENT_SIZE = RECORD_LENGTH_SIZE + 3 * DOUBLE_SIZE + 3 + 2 * POSE_SIZE + 4 * INT32_SIZE + COUNT_SIZE;
        constexpr size_t QUANTITY_SIZE = RECORD_LENGTH_SIZE + 1 + INT32_SIZE + 4 * COUNT_SIZE + 1;
        constexpr size_t TAG_STATISTICS_SIZE = RECORD_LENGTH_SIZE + 2 * INT32_SIZE + 5 * DOUBLE_SIZE;

        bool isValidUtf8(const uint8_t *data, size_t size) {
            size_t i = 0;
            while (i < size) {
                const uint8_t byte = data[i];
                if (byte <= 0x7F) {
                    i += 1;
                } else if (byte >= 0xC2 && byte <= 0xDF) {
                    if (i + 1 >= size || (data[i + 1] & 0xC0) != 0x80)
                        return false;
                    i += 2;
                } else if (byte >= 0xE0 && byte <= 0xEF) {
                    if (i + 2 >= size || (data[i + 1] & 0xC0) != 0x80 || (data[i + 2] & 0xC0) != 0x80)
                        return false;
                    const uint32_t codePoint = ((static_cast<uint32_t>(byte & 0x0F) << 12) |
                                                (static_cast<uint32_t>(data[i + 1] & 0x3F) << 6) |
                                                static_cast<uint32_t>(data[i + 2] & 0x3F));
                    if (codePoint < 0x800 || (codePoint >= 0xD800 && codePoint <= 0xDFFF))
                        return false;
                    i += 3;
                } else if (byte >= 0xF0 && byte <= 0xF4) {
                    if (i + 3 >= size || (data[i + 1] & 0xC0) != 0x80 || (data[i + 2] & 0xC0) != 0x80 || (data[i + 3] & 0xC0) != 0x80)
                        return false;
                    const uint32_t codePoint = ((static_cast<uint32_t>(byte & 0x07) << 18) |
                                                (static_cast<uint32_t>(data[i + 1] & 0x3F) << 12) |
                                                (static_cast<uint32_t>(data[i + 2] & 0x3F) << 6) |
                                                static_cast<uint32_t>(data[i + 3] & 0x3F));
                    if (codePoint < 0x10000 || codePoint > 0x10FFFF)
                        return false;
                    i += 4;
                } else {
                    return false;
                }
            }
            return true;
        }

        class Writer {
        public:
            explicit Writer(WireFormat::MessageType type) {
                writeUint8(static_cast<uint8_t>(type));
                writeLittleEndian(WireFormat::FORMAT_VERSION, 2);
            }

            void writeUint8(uint8_t value) {
                bytes.push_back(value);
            }

            void writeInt32(int32_t value) {
                writeLittleEndian(static_cast<uint32_t>(value), 4);
            }

            void writeInt64(int64_t value) {
                writeLittleEndian(static_cast<uint64_t>(value), 8);
            }

            void writeUint64(uint64_t value) {
                writeLittleEndian(value, 8);
            }

            void writeDouble(double value) {
                uint64_t bits = 0;
                std::memcpy(&bits, &value, sizeof(bits));
                writeLittleEndian(bits, 8);
            }

            void writeBool(bool value) {
                writeUint8(value ? 1 : 0);
            }

            void writeCount(size_t count) {
                if (count > std::numeric_limits<uint32_t>::max())
                    throw std::length_error("WireFormat count exceeds 32-bit unsigned limit");
                writeLittleEndian(static_cast<uint32_t>(count), 4);
            }

            void writeString(const std::string &value) {
                writeCount(value.size());
                bytes.insert(bytes.end(), value.begin(), value.end());
            }

            /**
             * Writes a record: its length, then the fields the function writes.
             */
            template<typename WriteFields>
            void writeRecord(WriteFields writeFields) {
                const size_t lengthPosition = bytes.size();
                writeCount(0);
                writeFields();
                const uint64_t length = bytes.size() - lengthPosition - RECORD_LENGTH_SIZE;
                if (length > std::numeric_limits<uint32_t>::max())
                    throw std::length_error("WireFormat record length exceeds 32-bit unsigned limit");
                for (size_t i = 0; i < RECORD_LENGTH_SIZE; i++)
                    bytes[lengthPosition + i] = static_cast<uint8_t>(length >> (8 * i));
            }

            std::vector<uint8_t> takeBytes() {
                return std::move(bytes);
            }

        private:
            void writeLittleEndian(uint64_t value, size_t size) {
                for (size_t i = 0; i < size; i++)
                    bytes.push_back(static_cast<uint8_t>(value >> (8 * i)));
            }

            std::vector<uint8_t> bytes;
        };

        struct ReadState {
            bool hasFailed = false;
            std::string errorMessage;
        };

        /**
         * Reads one record's fields. A field missing at the record's end, from an older writer, reads as the given default value. A field cut
         * off in the middle, a record longer than the bytes left, or a count larger than the bytes left can hold fails the whole message,
         * after which every read gives its default.
         */
        class Reader {
        public:
            Reader(const uint8_t *data, size_t size, ReadState &state) : position(data), end(data + size), state(state) {
            }

            void fail(const std::string &message) {
                if (!state.hasFailed) {
                    state.hasFailed = true;
                    state.errorMessage = message;
                }
                position = end;
            }

            bool hasFailed() const {
                return state.hasFailed;
            }

            size_t getRemainingSize() const {
                return static_cast<size_t>(end - position);
            }

            uint8_t readUint8(uint8_t defaultValue) {
                return static_cast<uint8_t>(readLittleEndian(1, defaultValue));
            }

            int32_t readInt32(int32_t defaultValue) {
                return static_cast<int32_t>(static_cast<uint32_t>(readLittleEndian(4, static_cast<uint32_t>(defaultValue))));
            }

            int64_t readInt64(int64_t defaultValue) {
                return static_cast<int64_t>(readLittleEndian(8, static_cast<uint64_t>(defaultValue)));
            }

            uint64_t readUint64(uint64_t defaultValue) {
                return readLittleEndian(8, defaultValue);
            }

            double readDouble(double defaultValue) {
                uint64_t defaultBits = 0;
                std::memcpy(&defaultBits, &defaultValue, sizeof(defaultBits));
                const uint64_t bits = readLittleEndian(8, defaultBits);
                double value = 0;
                std::memcpy(&value, &bits, sizeof(value));
                return value;
            }

            bool readBool(bool defaultValue) {
                const uint8_t value = readUint8(defaultValue ? 1 : 0);
                if (value > 1)
                    fail("A boolean is neither 0 nor 1");
                return value == 1;
            }

            /**
             * @return the count, or 0 after failing when the bytes left cannot hold that many elements of the given minimum size
             */
            uint32_t readCount(size_t minimumElementSize) {
                const auto count = static_cast<uint32_t>(readLittleEndian(4, 0));
                if (static_cast<uint64_t>(count) * minimumElementSize > getRemainingSize()) {
                    fail("A count is larger than the bytes left can hold");
                    return 0;
                }
                return count;
            }

            std::string readString(const std::string &defaultValue) {
                if (getRemainingSize() == 0)
                    return defaultValue;
                const uint32_t size = readCount(1);
                if (hasFailed())
                    return defaultValue;
                if (!isValidUtf8(position, size)) {
                    fail("A string is not valid UTF-8");
                    return defaultValue;
                }
                std::string value(reinterpret_cast<const char *>(position), size);
                position += size;
                return value;
            }

            /**
             * @param isRequired whether the record must be there, as an element of a list or a value whose presence was written, rather than
             *                   a field an older writer may not have written
             * @return a reader of the next record, which this reader moves past
             */
            Reader readRecord(bool isRequired) {
                if (getRemainingSize() == 0 && !isRequired)
                    return Reader(position, 0, state);
                if (getRemainingSize() < RECORD_LENGTH_SIZE) {
                    fail("A record is cut off");
                    return Reader(end, 0, state);
                }
                const auto length = static_cast<uint32_t>(readLittleEndian(4, 0));
                if (isRequired && length == 0) {
                    fail("A required record is empty");
                    return Reader(end, 0, state);
                }
                if (length > getRemainingSize()) {
                    fail("A record is longer than the bytes left");
                    return Reader(end, 0, state);
                }
                const Reader record(position, length, state);
                position += length;
                return record;
            }

        private:
            uint64_t readLittleEndian(size_t size, uint64_t defaultValue) {
                if (hasFailed() || getRemainingSize() == 0)
                    return defaultValue;
                if (getRemainingSize() < size) {
                    fail("A field is cut off");
                    return defaultValue;
                }
                uint64_t value = 0;
                for (size_t i = 0; i < size; i++)
                    value |= static_cast<uint64_t>(position[i]) << (8 * i);
                position += size;
                return value;
            }

            const uint8_t *position;
            const uint8_t *end;
            ReadState &state;
        };

        template<typename Enum>
        void writeEnum(Writer &writer, Enum value) {
            writer.writeUint8(static_cast<uint8_t>(value));
        }

        /**
         * Reads an enum written by writeEnum. Every enum here has codes 0 to its last code, with no gaps.
         */
        template<typename Enum>
        Enum readEnum(Reader &reader, Enum defaultValue, Enum lastValue) {
            const uint8_t code = reader.readUint8(static_cast<uint8_t>(defaultValue));
            if (code > static_cast<uint8_t>(lastValue)) {
                reader.fail("An enum code is unknown");
                return defaultValue;
            }
            return static_cast<Enum>(code);
        }

        void writePose(Writer &writer, const gtsam::Pose3 &pose) {
            gtsam::Quaternion quaternion = pose.rotation().toQuaternion();
            if (quaternion.w() < 0)
                quaternion.coeffs() = -quaternion.coeffs();
            writer.writeDouble(pose.x());
            writer.writeDouble(pose.y());
            writer.writeDouble(pose.z());
            writer.writeDouble(quaternion.w());
            writer.writeDouble(quaternion.x());
            writer.writeDouble(quaternion.y());
            writer.writeDouble(quaternion.z());
        }

        /**
         * Reads a pose. The rotation matrix comes from the quaternion's homogeneous form, which is the rotation for a unit quaternion and the
         * rotation scaled by the squared norm otherwise, so a quaternion that is not a unit quaternion (including zero) gives a matrix that
         * is not orthonormal, which the core rejects. GTSAM's quaternion constructor would normalize it, and turn zero into the identity.
         */
        gtsam::Pose3 readPose(Reader &reader, bool isRequired = false) {
            if (reader.getRemainingSize() == 0) {
                if (isRequired)
                    reader.fail("A pose is missing");
                return gtsam::Pose3();
            }
            if (reader.getRemainingSize() < POSE_SIZE) {
                reader.fail("A pose is cut off");
                return gtsam::Pose3();
            }
            const double x = reader.readDouble(0), y = reader.readDouble(0), z = reader.readDouble(0);
            const double w = reader.readDouble(1), qx = reader.readDouble(0), qy = reader.readDouble(0), qz = reader.readDouble(0);
            gtsam::Matrix3 rotation;
            rotation << w * w + qx * qx - qy * qy - qz * qz, 2 * (qx * qy - w * qz), 2 * (qx * qz + w * qy),
                    2 * (qx * qy + w * qz), w * w - qx * qx + qy * qy - qz * qz, 2 * (qy * qz - w * qx),
                    2 * (qx * qz - w * qy), 2 * (qy * qz + w * qx), w * w - qx * qx - qy * qy + qz * qz;
            return gtsam::Pose3(gtsam::Rot3(rotation), gtsam::Point3(x, y, z));
        }

        void writeStandardDeviations(Writer &writer, const PoseStandardDeviations &standardDeviations) {
            for (const double value : {standardDeviations.x, standardDeviations.y, standardDeviations.z, standardDeviations.roll,
                                       standardDeviations.pitch, standardDeviations.yaw})
                writer.writeDouble(value);
        }

        PoseStandardDeviations readStandardDeviations(Reader &reader, const PoseStandardDeviations &defaultValue) {
            if (reader.getRemainingSize() == 0)
                return defaultValue;
            if (reader.getRemainingSize() < STANDARD_DEVIATIONS_SIZE) {
                reader.fail("Standard deviations are cut off");
                return defaultValue;
            }
            PoseStandardDeviations standardDeviations;
            standardDeviations.x = reader.readDouble(defaultValue.x);
            standardDeviations.y = reader.readDouble(defaultValue.y);
            standardDeviations.z = reader.readDouble(defaultValue.z);
            standardDeviations.roll = reader.readDouble(defaultValue.roll);
            standardDeviations.pitch = reader.readDouble(defaultValue.pitch);
            standardDeviations.yaw = reader.readDouble(defaultValue.yaw);
            return standardDeviations;
        }

        void writeIntrinsics(Writer &writer, const CameraModel::Intrinsics &intrinsics) {
            for (int i = 0; i < intrinsics.size(); i++)
                writer.writeDouble(intrinsics(i));
        }

        CameraModel::Intrinsics readIntrinsics(Reader &reader, const CameraModel::Intrinsics &defaultValue) {
            if (reader.getRemainingSize() == 0)
                return defaultValue;
            if (reader.getRemainingSize() < INTRINSICS_SIZE) {
                reader.fail("Camera intrinsics are cut off");
                return defaultValue;
            }
            CameraModel::Intrinsics intrinsics;
            for (int i = 0; i < intrinsics.size(); i++)
                intrinsics(i) = reader.readDouble(defaultValue(i));
            return intrinsics;
        }

        void writeDoubles(Writer &writer, const std::vector<double> &values) {
            writer.writeCount(values.size());
            for (const double value : values)
                writer.writeDouble(value);
        }

        std::vector<double> readDoubles(Reader &reader) {
            const uint32_t count = reader.readCount(DOUBLE_SIZE);
            std::vector<double> values;
            values.reserve(count);
            for (uint32_t i = 0; i < count; i++)
                values.push_back(reader.readDouble(0));
            return values;
        }

        void writeTagEstimation(Writer &writer, const TagEstimationConfig &tagEstimation) {
            writer.writeRecord([&] {
                writeEnum(writer, tagEstimation.mode);
                writeEnum(writer, tagEstimation.gauge);
                writer.writeInt32(tagEstimation.referenceTagID);
                writeEnum(writer, tagEstimation.referenceTagHold);
                writer.writeDouble(tagEstimation.priorPositionStandardDeviationMeters);
                writer.writeDouble(tagEstimation.priorAngleStandardDeviationRadians);
                writer.writeDouble(tagEstimation.referenceTagHoldStandardDeviation);
            });
        }

        TagEstimationConfig readTagEstimation(Reader &parent) {
            Reader reader = parent.readRecord(false);
            TagEstimationConfig tagEstimation;
            tagEstimation.mode = readEnum(reader, tagEstimation.mode, EstimationMode::ESTIMATED);
            tagEstimation.gauge = readEnum(reader, tagEstimation.gauge, TagGauge::REFERENCE_TAG);
            tagEstimation.referenceTagID = reader.readInt32(tagEstimation.referenceTagID);
            tagEstimation.referenceTagHold = readEnum(reader, tagEstimation.referenceTagHold, ReferenceTagHold::PLANAR_POSE);
            tagEstimation.priorPositionStandardDeviationMeters = reader.readDouble(tagEstimation.priorPositionStandardDeviationMeters);
            tagEstimation.priorAngleStandardDeviationRadians = reader.readDouble(tagEstimation.priorAngleStandardDeviationRadians);
            tagEstimation.referenceTagHoldStandardDeviation = reader.readDouble(tagEstimation.referenceTagHoldStandardDeviation);
            return tagEstimation;
        }

        void writeCamera(Writer &writer, int cameraID, const CameraConfig &camera) {
            writer.writeRecord([&] {
                writer.writeInt32(cameraID);
                writePose(writer, camera.robotToCamera);
                writeIntrinsics(writer, camera.intrinsics);
                writer.writeDouble(camera.pixelStandardDeviation);
                writer.writeDouble(camera.timeOffsetSeconds);
                writeEnum(writer, camera.mountMode);
                writeEnum(writer, camera.intrinsicsMode);
                writeEnum(writer, camera.timeOffsetMode);
                writeStandardDeviations(writer, camera.mountPriorStandardDeviations);
                writeIntrinsics(writer, camera.intrinsicsPriorStandardDeviations);
                writer.writeDouble(camera.timeOffsetPriorStandardDeviationSeconds);
                writer.writeDouble(camera.captureTimeStandardDeviationSeconds);
                writer.writeDouble(camera.tagShiftStandardDeviationPixels);
            });
        }

        std::pair<int, CameraConfig> readCamera(Reader &parent) {
            Reader reader = parent.readRecord(true);
            CameraConfig camera;
            const int cameraID = reader.readInt32(0);
            camera.robotToCamera = readPose(reader);
            camera.intrinsics = readIntrinsics(reader, camera.intrinsics);
            camera.pixelStandardDeviation = reader.readDouble(camera.pixelStandardDeviation);
            camera.timeOffsetSeconds = reader.readDouble(camera.timeOffsetSeconds);
            camera.mountMode = readEnum(reader, camera.mountMode, EstimationMode::ESTIMATED);
            camera.intrinsicsMode = readEnum(reader, camera.intrinsicsMode, EstimationMode::ESTIMATED);
            camera.timeOffsetMode = readEnum(reader, camera.timeOffsetMode, EstimationMode::ESTIMATED);
            camera.mountPriorStandardDeviations = readStandardDeviations(reader, camera.mountPriorStandardDeviations);
            camera.intrinsicsPriorStandardDeviations = readIntrinsics(reader, camera.intrinsicsPriorStandardDeviations);
            camera.timeOffsetPriorStandardDeviationSeconds = reader.readDouble(camera.timeOffsetPriorStandardDeviationSeconds);
            // A config from before these settings ran without them, whatever the defaults are now.
            camera.captureTimeStandardDeviationSeconds = reader.readDouble(0);
            camera.tagShiftStandardDeviationPixels = reader.readDouble(0);
            return {cameraID, camera};
        }

        void writeReinit(Writer &writer, const LocalizerConfig::Reinit &reinit) {
            writer.writeRecord([&] {
                writer.writeBool(reinit.isEnabled);
                for (const double value : {reinit.rewindBufferSeconds, reinit.candidateWindowSeconds, reinit.agreementDistanceMeters,
                                           reinit.agreementAngleRadians})
                    writer.writeDouble(value);
                writer.writeInt32(reinit.minimumAgreeingCandidates);
                for (const double value : {reinit.maximumSingleTagAmbiguity, reinit.singleTagHeadingToleranceRadians,
                                           reinit.maximumCandidateTagDistanceMeters, reinit.maximumCandidateReprojectionErrorPixels,
                                           reinit.headingCorrectionMinimumAngleRadians, reinit.headingCorrectionMinimumSpanSeconds,
                                           reinit.cooldownSeconds, reinit.positionStandardDeviationMeters, reinit.headingStandardDeviationRadians,
                                           reinit.contradictionSeconds})
                    writer.writeDouble(value);
            });
        }

        LocalizerConfig::Reinit readReinit(Reader &parent) {
            Reader reader = parent.readRecord(false);
            LocalizerConfig::Reinit reinit;
            reinit.isEnabled = reader.readBool(reinit.isEnabled);
            for (double *value : {&reinit.rewindBufferSeconds, &reinit.candidateWindowSeconds, &reinit.agreementDistanceMeters,
                                  &reinit.agreementAngleRadians})
                *value = reader.readDouble(*value);
            reinit.minimumAgreeingCandidates = reader.readInt32(reinit.minimumAgreeingCandidates);
            for (double *value : {&reinit.maximumSingleTagAmbiguity, &reinit.singleTagHeadingToleranceRadians,
                                  &reinit.maximumCandidateTagDistanceMeters, &reinit.maximumCandidateReprojectionErrorPixels,
                                  &reinit.headingCorrectionMinimumAngleRadians, &reinit.headingCorrectionMinimumSpanSeconds,
                                  &reinit.cooldownSeconds, &reinit.positionStandardDeviationMeters, &reinit.headingStandardDeviationRadians})
                *value = reader.readDouble(*value);
            // A config from before the setting recovered only when LOST, whatever the default is now.
            reinit.contradictionSeconds = reader.readDouble(std::numeric_limits<double>::infinity());
            return reinit;
        }

        void writeGyroTilt(Writer &writer, const LocalizerConfig::GyroTilt &gyroTilt) {
            writer.writeRecord([&] {
                writer.writeBool(gyroTilt.isEnabled);
                writer.writeDouble(gyroTilt.heightStandardDeviationMeters);
                writer.writeDouble(gyroTilt.tiltStandardDeviationRadians);
            });
        }

        LocalizerConfig::GyroTilt readGyroTilt(Reader &parent) {
            Reader reader = parent.readRecord(false);
            LocalizerConfig::GyroTilt gyroTilt;
            // A config from before the setting ran without it, whatever the default is now.
            gyroTilt.isEnabled = reader.readBool(false);
            gyroTilt.heightStandardDeviationMeters = reader.readDouble(gyroTilt.heightStandardDeviationMeters);
            gyroTilt.tiltStandardDeviationRadians = reader.readDouble(gyroTilt.tiltStandardDeviationRadians);
            return gyroTilt;
        }

        /**
         * @return the config's plain numbers, in the order they are written and read
         */
        std::vector<double *> getConfigNumbers(LocalizerConfig &config) {
            return {&config.fieldLengthMeters, &config.fieldWidthMeters, &config.poseKeyRateHertz, &config.smootherLagSeconds,
                    &config.covarianceIntervalSeconds, &config.estimationReportIntervalSeconds, &config.estimationUpdateIntervalSeconds,
                    &config.huberThreshold, &config.frameGateProbability, &config.maximumFrameWaitSeconds,
                    &config.planarHeightStandardDeviationMeters, &config.planarTiltStandardDeviationRadians, &config.degradedAfterSeconds,
                    &config.lostAfterSeconds, &config.maximumOdometryStepSeconds, &config.maximumOdometryStepMeters,
                    &config.maximumOdometryStepRadians, &config.maximumAbsolutePixel, &config.maximumAbsoluteFieldCoordinateMeters,
                    &config.minimumStandardDeviation, &config.maximumStandardDeviation, &config.maximumOdometryGapSeconds,
                    &config.maximumSpeedMetersPerSecond, &config.maximumAngularSpeedRadiansPerSecond};
        }

        void writeModuleLocations(Writer &writer, const std::vector<SwerveModuleLocation> &moduleLocations) {
            writer.writeCount(moduleLocations.size());
            for (const SwerveModuleLocation &location : moduleLocations) {
                writer.writeDouble(location.xMeters);
                writer.writeDouble(location.yMeters);
            }
        }

        /**
         * The count missing at the record's end, from a writer before the locations, reads as none.
         */
        std::vector<SwerveModuleLocation> readModuleLocations(Reader &reader) {
            const uint32_t count = reader.readCount(SWERVE_MODULE_LOCATION_SIZE);
            std::vector<SwerveModuleLocation> moduleLocations(count);
            for (SwerveModuleLocation &location : moduleLocations) {
                location.xMeters = reader.readDouble(location.xMeters);
                location.yMeters = reader.readDouble(location.yMeters);
            }
            return moduleLocations;
        }

        void writeModuleReadings(Writer &writer, const std::vector<SwerveModuleReading> &moduleReadings) {
            writer.writeCount(moduleReadings.size());
            for (const SwerveModuleReading &reading : moduleReadings) {
                writer.writeDouble(reading.driveDistanceChangeMeters);
                writer.writeDouble(reading.startSteeringAngleRadians);
                writer.writeDouble(reading.endSteeringAngleRadians);
            }
        }

        /**
         * The count missing at the record's end, from a writer before the readings, reads as none.
         */
        std::vector<SwerveModuleReading> readModuleReadings(Reader &reader) {
            const uint32_t count = reader.readCount(SWERVE_MODULE_READING_SIZE);
            std::vector<SwerveModuleReading> moduleReadings(count);
            for (SwerveModuleReading &reading : moduleReadings) {
                reading.driveDistanceChangeMeters = reader.readDouble(reading.driveDistanceChangeMeters);
                reading.startSteeringAngleRadians = reader.readDouble(reading.startSteeringAngleRadians);
                reading.endSteeringAngleRadians = reader.readDouble(reading.endSteeringAngleRadians);
            }
            return moduleReadings;
        }

        /**
         * Reads past a step's module readings, with the checks of reading them.
         */
        void skipModuleReadings(Reader &reader) {
            const uint32_t count = reader.readCount(SWERVE_MODULE_READING_SIZE);
            for (uint32_t i = 0; i < count; i++)
                for (size_t value = 0; value < SWERVE_MODULE_READING_SIZE / sizeof(double); value++)
                    reader.readDouble(0);
        }

        void writePoseCandidate(Writer &writer, const PoseCandidate &candidate) {
            writer.writeRecord([&] {
                writer.writeInt32(candidate.cameraID);
                writer.writeDouble(candidate.timeSeconds);
                writePose(writer, candidate.fieldToRobot);
                writer.writeDouble(candidate.ambiguity);
                writer.writeInt32(candidate.tagCount);
            });
        }

        PoseCandidate readPoseCandidate(Reader &parent) {
            Reader reader = parent.readRecord(true);
            PoseCandidate candidate;
            candidate.cameraID = reader.readInt32(candidate.cameraID);
            candidate.timeSeconds = reader.readDouble(candidate.timeSeconds);
            candidate.fieldToRobot = readPose(reader);
            candidate.ambiguity = reader.readDouble(candidate.ambiguity);
            candidate.tagCount = reader.readInt32(candidate.tagCount);
            return candidate;
        }

        void writeTagFrame(Writer &writer, const TagFrame &frame) {
            writer.writeRecord([&] {
                writer.writeInt32(frame.cameraID);
                writer.writeDouble(frame.captureTimeSeconds);
                writer.writeCount(frame.tags.size());
                for (const TagObservation &tag : frame.tags) {
                    writer.writeRecord([&] {
                        writer.writeInt32(tag.tagID);
                        for (const double corner : tag.cornersPixels)
                            writer.writeDouble(corner);
                    });
                }
                writer.writeBool(frame.robotToCamera.has_value());
                if (frame.robotToCamera.has_value())
                    writePose(writer, frame.robotToCamera.value());
            });
        }

        TagFrame readTagFrame(Reader &parent) {
            Reader reader = parent.readRecord(true);
            TagFrame frame;
            frame.cameraID = reader.readInt32(frame.cameraID);
            frame.captureTimeSeconds = reader.readDouble(frame.captureTimeSeconds);
            const uint32_t tagCount = reader.readCount(TAG_OBSERVATION_SIZE);
            for (uint32_t i = 0; i < tagCount; i++) {
                Reader tagReader = reader.readRecord(true);
                TagObservation tag;
                tag.tagID = tagReader.readInt32(tag.tagID);
                if (tagReader.getRemainingSize() > 0 && tagReader.getRemainingSize() < TAG_CORNERS_SIZE)
                    tagReader.fail("Tag corners are cut off");
                for (double &corner : tag.cornersPixels)
                    corner = tagReader.readDouble(0);
                frame.tags.push_back(tag);
            }
            if (reader.readBool(false))
                frame.robotToCamera = readPose(reader, true);
            return frame;
        }

        void writeFrameReport(Writer &writer, const FrameReport &report) {
            writer.writeRecord([&] {
                writer.writeInt32(report.cameraID);
                writer.writeDouble(report.captureTimeSeconds);
                writeEnum(writer, report.decision);
                writer.writeDouble(report.chiSquare);
                writer.writeDouble(report.chiSquareThreshold);
                writer.writeDouble(report.rmsPixelError);
                writer.writeCount(report.tagIDs.size());
                for (const int tagID : report.tagIDs)
                    writer.writeInt32(tagID);
            });
        }

        FrameReport readFrameReport(Reader &parent) {
            Reader reader = parent.readRecord(true);
            FrameReport report;
            report.cameraID = reader.readInt32(report.cameraID);
            report.captureTimeSeconds = reader.readDouble(report.captureTimeSeconds);
            report.decision = readEnum(reader, report.decision, FrameDecision::REJECTED_INVALID);
            report.chiSquare = reader.readDouble(report.chiSquare);
            report.chiSquareThreshold = reader.readDouble(report.chiSquareThreshold);
            report.rmsPixelError = reader.readDouble(report.rmsPixelError);
            const uint32_t tagCount = reader.readCount(INT32_SIZE);
            for (uint32_t i = 0; i < tagCount; i++)
                report.tagIDs.push_back(reader.readInt32(0));
            return report;
        }

        void writeReinitEvent(Writer &writer, const ReinitEvent &event) {
            writer.writeRecord([&] {
                writer.writeDouble(event.timeSeconds);
                writer.writeBool(event.wasRequested);
                writer.writeBool(event.hadPreviousPose);
                writePose(writer, event.previousPose);
                writePose(writer, event.newPose);
                writer.writeDouble(event.distanceMeters);
                writer.writeDouble(event.distanceStandardDeviations);
                writer.writeInt32(event.agreeingCandidates);
                writer.writeInt32(event.agreeingCameras);
                writer.writeCount(event.candidates.size());
                for (const PoseCandidate &candidate : event.candidates)
                    writePoseCandidate(writer, candidate);
                writer.writeBool(event.isHeadingCorrected);
                writer.writeInt32(event.acceptedFramesSincePreviousReinit);
                writer.writeInt32(event.rejectedFramesSincePreviousReinit);
            });
        }

        ReinitEvent readReinitEvent(Reader &parent) {
            Reader reader = parent.readRecord(true);
            ReinitEvent event;
            event.timeSeconds = reader.readDouble(event.timeSeconds);
            event.wasRequested = reader.readBool(event.wasRequested);
            event.hadPreviousPose = reader.readBool(event.hadPreviousPose);
            event.previousPose = readPose(reader);
            event.newPose = readPose(reader);
            event.distanceMeters = reader.readDouble(event.distanceMeters);
            event.distanceStandardDeviations = reader.readDouble(event.distanceStandardDeviations);
            event.agreeingCandidates = reader.readInt32(event.agreeingCandidates);
            event.agreeingCameras = reader.readInt32(event.agreeingCameras);
            const uint32_t candidateCount = reader.readCount(POSE_CANDIDATE_SIZE);
            for (uint32_t i = 0; i < candidateCount; i++)
                event.candidates.push_back(readPoseCandidate(reader));
            event.isHeadingCorrected = reader.readBool(event.isHeadingCorrected);
            event.acceptedFramesSincePreviousReinit = reader.readInt32(event.acceptedFramesSincePreviousReinit);
            event.rejectedFramesSincePreviousReinit = reader.readInt32(event.rejectedFramesSincePreviousReinit);
            return event;
        }

        void writeEstimationReport(Writer &writer, const EstimationReport &report) {
            writer.writeRecord([&] {
                writer.writeDouble(report.timeSeconds);
                writer.writeCount(report.quantities.size());
                for (const QuantityEstimate &quantity : report.quantities) {
                    writer.writeRecord([&] {
                        writeEnum(writer, quantity.kind);
                        writer.writeInt32(quantity.id);
                        writeDoubles(writer, quantity.value);
                        writeDoubles(writer, quantity.startValue);
                        writeDoubles(writer, quantity.standardDeviations);
                        writeDoubles(writer, quantity.priorStandardDeviations);
                        writer.writeBool(quantity.isTightened);
                    });
                }
                writer.writeCount(report.tagStatistics.size());
                for (const auto &[tagID, statistics] : report.tagStatistics) {
                    writer.writeRecord([&] {
                        writer.writeInt32(tagID);
                        writer.writeInt32(statistics.frameCount);
                        for (const double value : {statistics.minimumDistanceMeters, statistics.maximumDistanceMeters,
                                                   statistics.minimumViewAngleRadians, statistics.maximumViewAngleRadians,
                                                   statistics.rmsPixelError})
                            writer.writeDouble(value);
                    });
                }
            });
        }

        EstimationReport readEstimationReport(Reader &parent) {
            Reader reader = parent.readRecord(true);
            EstimationReport report;
            report.timeSeconds = reader.readDouble(report.timeSeconds);
            const uint32_t quantityCount = reader.readCount(QUANTITY_SIZE);
            for (uint32_t i = 0; i < quantityCount; i++) {
                Reader quantityReader = reader.readRecord(true);
                QuantityEstimate quantity;
                quantity.kind = readEnum(quantityReader, quantity.kind, QuantityKind::ODOMETRY_SCALE);
                quantity.id = quantityReader.readInt32(quantity.id);
                quantity.value = readDoubles(quantityReader);
                quantity.startValue = readDoubles(quantityReader);
                quantity.standardDeviations = readDoubles(quantityReader);
                quantity.priorStandardDeviations = readDoubles(quantityReader);
                quantity.isTightened = quantityReader.readBool(quantity.isTightened);
                report.quantities.push_back(std::move(quantity));
            }
            const uint32_t tagCount = reader.readCount(TAG_STATISTICS_SIZE);
            for (uint32_t i = 0; i < tagCount; i++) {
                Reader statisticsReader = reader.readRecord(true);
                const int tagID = statisticsReader.readInt32(0);
                TagObservationStatistics statistics;
                statistics.frameCount = statisticsReader.readInt32(statistics.frameCount);
                for (double *value : {&statistics.minimumDistanceMeters, &statistics.maximumDistanceMeters, &statistics.minimumViewAngleRadians,
                                      &statistics.maximumViewAngleRadians, &statistics.rmsPixelError})
                    *value = statisticsReader.readDouble(*value);
                if (!report.tagStatistics.emplace(tagID, statistics).second)
                    reader.fail("A tag's statistics appear twice");
            }
            return report;
        }

        void writeInputProblemCounts(Writer &writer, const InputProblemCounts &counts) {
            writer.writeRecord([&] {
                for (const int count : {counts.odometry, counts.resets, counts.tagFrames, counts.poseCandidates, counts.unknownTags,
                                        counts.odometryGaps, counts.odometryTimeJumps})
                    writer.writeInt32(count);
            });
        }

        InputProblemCounts readInputProblemCounts(Reader &parent) {
            Reader reader = parent.readRecord(false);
            InputProblemCounts counts;
            for (int *count : {&counts.odometry, &counts.resets, &counts.tagFrames, &counts.poseCandidates, &counts.unknownTags,
                               &counts.odometryGaps, &counts.odometryTimeJumps})
                *count = reader.readInt32(*count);
            return counts;
        }

        /**
         * Checks the envelope, reads the message's record with the function, and checks that nothing follows it. It never throws.
         */
        template<typename Value, typename ReadFields>
        std::optional<Value> decodeMessage(const uint8_t *data, size_t size, WireFormat::MessageType type, std::string &errorMessage,
                                           ReadFields readFields) {
            try {
                if (data == nullptr || size < ENVELOPE_SIZE + RECORD_LENGTH_SIZE) {
                    errorMessage = "The message is too short";
                    return std::nullopt;
                }
                if (data[0] != static_cast<uint8_t>(type)) {
                    errorMessage = "The message is of another type";
                    return std::nullopt;
                }
                const uint16_t version = static_cast<uint16_t>(data[1] | (data[2] << 8));
                if (version != WireFormat::FORMAT_VERSION) {
                    errorMessage = "The message has format version " + std::to_string(version) + ", not " +
                                   std::to_string(WireFormat::FORMAT_VERSION);
                    return std::nullopt;
                }

                ReadState state;
                Reader message(data + ENVELOPE_SIZE, size - ENVELOPE_SIZE, state);
                Reader record = message.readRecord(true);
                Value value = readFields(record);
                if (!state.hasFailed && message.getRemainingSize() != 0)
                    message.fail("Bytes follow the message");
                if (state.hasFailed) {
                    errorMessage = state.errorMessage;
                    return std::nullopt;
                }
                return value;
            } catch (const std::exception &exception) {
                errorMessage = std::string("The message could not be read: ") + exception.what();
            } catch (...) {
                errorMessage = "The message could not be read";
            }
            return std::nullopt;
        }
    }

    std::vector<uint8_t> WireFormat::encodeConfig(const LocalizerConfig &config) {
        Writer writer(MessageType::CONFIG);
        writer.writeRecord([&] {
            writer.writeCount(config.tags.size());
            for (const auto &[tagID, tag] : config.tags) {
                writer.writeRecord([&] {
                    writer.writeInt32(tagID);
                    writePose(writer, tag.fieldToTag);
                    writer.writeDouble(tag.sizeMeters);
                });
            }
            writeTagEstimation(writer, config.tagEstimation);
            writer.writeDouble(config.odometryScale);
            writeEnum(writer, config.odometryScaleMode);
            writer.writeDouble(config.odometryScalePriorStandardDeviation);
            writer.writeCount(config.cameras.size());
            for (const auto &[cameraID, camera] : config.cameras)
                writeCamera(writer, cameraID, camera);
            writer.writeInt32(config.relinearizeSkip);
            LocalizerConfig numbersSource = config;
            for (const double *value : getConfigNumbers(numbersSource))
                writer.writeDouble(*value);
            writeReinit(writer, config.reinit);
            writeModuleLocations(writer, config.swerveModuleLocations);
            writeGyroTilt(writer, config.gyroTilt);
        });
        return writer.takeBytes();
    }

    std::optional<LocalizerConfig> WireFormat::decodeConfig(const uint8_t *data, size_t size, std::string &errorMessage) {
        return decodeMessage<LocalizerConfig>(data, size, MessageType::CONFIG, errorMessage, [](Reader &reader) {
            LocalizerConfig config;
            const uint32_t tagCount = reader.readCount(TAG_CONFIG_SIZE);
            for (uint32_t i = 0; i < tagCount; i++) {
                Reader tagReader = reader.readRecord(true);
                const int tagID = tagReader.readInt32(0);
                TagConfig tag;
                tag.fieldToTag = readPose(tagReader);
                tag.sizeMeters = tagReader.readDouble(tag.sizeMeters);
                if (!config.tags.emplace(tagID, tag).second)
                    reader.fail("A tag ID appears twice");
            }
            config.tagEstimation = readTagEstimation(reader);
            config.odometryScale = reader.readDouble(config.odometryScale);
            config.odometryScaleMode = readEnum(reader, config.odometryScaleMode, EstimationMode::ESTIMATED);
            config.odometryScalePriorStandardDeviation = reader.readDouble(config.odometryScalePriorStandardDeviation);
            const uint32_t cameraCount = reader.readCount(CAMERA_CONFIG_SIZE);
            for (uint32_t i = 0; i < cameraCount; i++) {
                const auto [cameraID, camera] = readCamera(reader);
                if (!config.cameras.emplace(cameraID, camera).second)
                    reader.fail("A camera ID appears twice");
            }
            config.relinearizeSkip = reader.readInt32(config.relinearizeSkip);
            for (double *value : getConfigNumbers(config))
                *value = reader.readDouble(*value);
            config.reinit = readReinit(reader);
            config.swerveModuleLocations = readModuleLocations(reader);
            config.gyroTilt = readGyroTilt(reader);
            return config;
        });
    }

    std::vector<uint8_t> WireFormat::encodeMap(const std::string &mapText) {
        Writer writer(MessageType::MAP);
        writer.writeRecord([&] {
            writer.writeString(mapText);
        });
        return writer.takeBytes();
    }

    std::optional<std::string> WireFormat::decodeMap(const uint8_t *data, size_t size, std::string &errorMessage) {
        return decodeMessage<std::string>(data, size, MessageType::MAP, errorMessage, [](Reader &reader) {
            return reader.readString("");
        });
    }

    std::vector<uint8_t> WireFormat::encodeBatch(const CycleBatch &batch) {
        Writer writer(MessageType::BATCH);
        writer.writeRecord([&] {
            writer.writeInt64(batch.cycleID);
            writer.writeDouble(batch.cycleTimeSeconds);
            writer.writeCount(batch.odometry.size());
            for (const OdometryStep &step : batch.odometry) {
                writer.writeRecord([&] {
                    writer.writeDouble(step.startTimeSeconds);
                    writer.writeDouble(step.endTimeSeconds);
                    writePose(writer, step.motion);
                    writeStandardDeviations(writer, step.standardDeviations);
                    writer.writeDouble(step.wheelYawChangeRadians);
                    writer.writeDouble(step.kinematicResidualMeters);
                    writer.writeBool(step.isCollisionDetected);
                    writer.writeBool(step.isGyroJump);
                    writer.writeDouble(step.gyroYawChangeRadians);
                    writeModuleReadings(writer, step.moduleReadings);
                    writer.writeDouble(step.gyroRollRadians);
                    writer.writeDouble(step.gyroPitchRadians);
                });
            }
            writer.writeCount(batch.resets.size());
            for (const PoseReset &reset : batch.resets) {
                writer.writeRecord([&] {
                    writer.writeDouble(reset.timeSeconds);
                    writePose(writer, reset.fieldToRobot);
                    writeStandardDeviations(writer, reset.standardDeviations);
                });
            }
            writer.writeCount(batch.tagFrames.size());
            for (const TagFrame &frame : batch.tagFrames)
                writeTagFrame(writer, frame);
            writer.writeCount(batch.poseCandidates.size());
            for (const PoseCandidate &candidate : batch.poseCandidates)
                writePoseCandidate(writer, candidate);
            writer.writeBool(batch.shouldReinit);
            writer.writeBool(batch.shouldFreezeMap);
        });
        return writer.takeBytes();
    }

    namespace {
        /**
         * @param shouldKeepModuleReadings whether the odometry steps keep their module readings, which the localizer does not use
         */
        std::optional<CycleBatch> decodeBatchMessage(const uint8_t *data, size_t size, bool shouldKeepModuleReadings, std::string &errorMessage) {
            return decodeMessage<CycleBatch>(data, size, WireFormat::MessageType::BATCH, errorMessage, [shouldKeepModuleReadings](Reader &reader) {
                CycleBatch batch;
                batch.cycleID = reader.readInt64(batch.cycleID);
                batch.cycleTimeSeconds = reader.readDouble(batch.cycleTimeSeconds);
                const uint32_t stepCount = reader.readCount(ODOMETRY_STEP_SIZE);
                batch.odometry.reserve(stepCount);
                for (uint32_t i = 0; i < stepCount; i++) {
                    Reader stepReader = reader.readRecord(true);
                    OdometryStep step;
                    step.startTimeSeconds = stepReader.readDouble(step.startTimeSeconds);
                    step.endTimeSeconds = stepReader.readDouble(step.endTimeSeconds);
                    step.motion = readPose(stepReader);
                    step.standardDeviations = readStandardDeviations(stepReader, step.standardDeviations);
                    step.wheelYawChangeRadians = stepReader.readDouble(step.wheelYawChangeRadians);
                    step.kinematicResidualMeters = stepReader.readDouble(step.kinematicResidualMeters);
                    step.isCollisionDetected = stepReader.readBool(step.isCollisionDetected);
                    step.isGyroJump = stepReader.readBool(step.isGyroJump);
                    step.gyroYawChangeRadians = stepReader.readDouble(step.gyroYawChangeRadians);
                    if (shouldKeepModuleReadings)
                        step.moduleReadings = readModuleReadings(stepReader);
                    else
                        skipModuleReadings(stepReader);
                    step.gyroRollRadians = stepReader.readDouble(step.gyroRollRadians);
                    step.gyroPitchRadians = stepReader.readDouble(step.gyroPitchRadians);
                    batch.odometry.push_back(std::move(step));
                }
                const uint32_t resetCount = reader.readCount(POSE_RESET_SIZE);
                for (uint32_t i = 0; i < resetCount; i++) {
                    Reader resetReader = reader.readRecord(true);
                    PoseReset reset;
                    reset.timeSeconds = resetReader.readDouble(reset.timeSeconds);
                    reset.fieldToRobot = readPose(resetReader);
                    reset.standardDeviations = readStandardDeviations(resetReader, reset.standardDeviations);
                    batch.resets.push_back(reset);
                }
                const uint32_t frameCount = reader.readCount(TAG_FRAME_SIZE);
                for (uint32_t i = 0; i < frameCount; i++)
                    batch.tagFrames.push_back(readTagFrame(reader));
                const uint32_t candidateCount = reader.readCount(POSE_CANDIDATE_SIZE);
                for (uint32_t i = 0; i < candidateCount; i++)
                    batch.poseCandidates.push_back(readPoseCandidate(reader));
                batch.shouldReinit = reader.readBool(batch.shouldReinit);
                batch.shouldFreezeMap = reader.readBool(batch.shouldFreezeMap);
                return batch;
            });
        }
    }

    std::optional<CycleBatch> WireFormat::decodeBatch(const uint8_t *data, size_t size, std::string &errorMessage) {
        return decodeBatchMessage(data, size, true, errorMessage);
    }

    std::optional<CycleBatch> WireFormat::decodeBatchWithoutModuleReadings(const uint8_t *data, size_t size, std::string &errorMessage) {
        return decodeBatchMessage(data, size, false, errorMessage);
    }

    std::vector<uint8_t> WireFormat::encodeResult(const CycleResult &result) {
        Writer writer(MessageType::RESULT);
        writer.writeRecord([&] {
            writer.writeInt64(result.cycleID);
            writer.writeBool(result.hasPose);
            writer.writeDouble(result.poseTimeSeconds);
            writePose(writer, result.fieldToRobot);
            writer.writeBool(result.hasCovariance);
            for (int row = 0; row < 6; row++)
                for (int column = 0; column < 6; column++)
                    writer.writeDouble(result.covariance(row, column));
            writer.writeDouble(result.covarianceAgeSeconds);
            writer.writeDouble(result.fieldXStandardDeviationMeters);
            writer.writeDouble(result.fieldYStandardDeviationMeters);
            writer.writeDouble(result.headingStandardDeviationRadians);
            writeEnum(writer, result.health);
            writer.writeDouble(result.secondsSinceLastAcceptedFrame);
            writer.writeBool(result.isFaulted);
            writer.writeString(result.faultMessage);
            writer.writeCount(result.frameReports.size());
            for (const FrameReport &report : result.frameReports)
                writeFrameReport(writer, report);
            writer.writeCount(result.reinitEvents.size());
            for (const ReinitEvent &event : result.reinitEvents)
                writeReinitEvent(writer, event);
            writer.writeInt32(result.reinitCount);
            writer.writeBool(result.estimationReport.has_value());
            if (result.estimationReport.has_value())
                writeEstimationReport(writer, result.estimationReport.value());
            writeInputProblemCounts(writer, result.inputProblemCounts);
            writer.writeUint64(result.variableCount);
            writer.writeUint64(result.factorCount);
        });
        return writer.takeBytes();
    }

    std::optional<CycleResult> WireFormat::decodeResult(const uint8_t *data, size_t size, std::string &errorMessage) {
        return decodeMessage<CycleResult>(data, size, MessageType::RESULT, errorMessage, [](Reader &reader) {
            CycleResult result;
            result.cycleID = reader.readInt64(result.cycleID);
            result.hasPose = reader.readBool(result.hasPose);
            if (result.hasPose && reader.getRemainingSize() < DOUBLE_SIZE + POSE_SIZE)
                reader.fail("Pose fields are cut off");
            result.poseTimeSeconds = reader.readDouble(result.poseTimeSeconds);
            result.fieldToRobot = readPose(reader);
            result.hasCovariance = reader.readBool(result.hasCovariance);
            if (reader.getRemainingSize() < COVARIANCE_SIZE && (result.hasCovariance || reader.getRemainingSize() > 0))
                reader.fail("Covariance is cut off");
            for (int row = 0; row < 6; row++)
                for (int column = 0; column < 6; column++)
                    result.covariance(row, column) = reader.readDouble(0);
            result.covarianceAgeSeconds = reader.readDouble(result.covarianceAgeSeconds);
            result.fieldXStandardDeviationMeters = reader.readDouble(result.fieldXStandardDeviationMeters);
            result.fieldYStandardDeviationMeters = reader.readDouble(result.fieldYStandardDeviationMeters);
            result.headingStandardDeviationRadians = reader.readDouble(result.headingStandardDeviationRadians);
            result.health = readEnum(reader, result.health, Health::LOST);
            result.secondsSinceLastAcceptedFrame = reader.readDouble(result.secondsSinceLastAcceptedFrame);
            result.isFaulted = reader.readBool(result.isFaulted);
            result.faultMessage = reader.readString(result.faultMessage);
            const uint32_t reportCount = reader.readCount(FRAME_REPORT_SIZE);
            for (uint32_t i = 0; i < reportCount; i++)
                result.frameReports.push_back(readFrameReport(reader));
            const uint32_t eventCount = reader.readCount(REINIT_EVENT_SIZE);
            for (uint32_t i = 0; i < eventCount; i++)
                result.reinitEvents.push_back(readReinitEvent(reader));
            result.reinitCount = reader.readInt32(result.reinitCount);
            if (reader.readBool(false))
                result.estimationReport = readEstimationReport(reader);
            result.inputProblemCounts = readInputProblemCounts(reader);
            result.variableCount = reader.readUint64(result.variableCount);
            result.factorCount = reader.readUint64(result.factorCount);
            return result;
        });
    }

    std::optional<WireFormat::MessageType> WireFormat::readMessageType(const uint8_t *data, size_t size) {
        if (data == nullptr || size < ENVELOPE_SIZE || static_cast<uint16_t>(data[1] | (data[2] << 8)) != FORMAT_VERSION)
            return std::nullopt;
        if (data[0] < static_cast<uint8_t>(MessageType::CONFIG) || data[0] > static_cast<uint8_t>(MessageType::RESULT))
            return std::nullopt;
        return static_cast<MessageType>(data[0]);
    }
}
