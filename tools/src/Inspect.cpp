#include "Inspect.h"

#include "OdometryCalibration.h"
#include "OdometryNoiseModel.h"

#include <cmath>
#include <cstdio>
#include <map>
#include <sstream>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        constexpr double DEGREES_PER_RADIAN = 180 / PI;

        std::string format(const char *pattern, double value) {
            char text[64];
            std::snprintf(text, sizeof(text), pattern, value);
            return text;
        }

        std::string formatPose(const gtsam::Pose3 &pose) {
            char text[160];
            std::snprintf(text, sizeof(text), "x %.4f, y %.4f, z %.4f m, roll %.2f, pitch %.2f, yaw %.2f deg", pose.x(), pose.y(), pose.z(),
                          pose.rotation().roll() * DEGREES_PER_RADIAN, pose.rotation().pitch() * DEGREES_PER_RADIAN,
                          pose.rotation().yaw() * DEGREES_PER_RADIAN);
            return text;
        }

        std::string getModeName(EstimationMode mode) {
            return mode == EstimationMode::ESTIMATED ? "ESTIMATED" : "FIXED";
        }

        void describeConfig(const LocalizerConfig &config, std::ostringstream &out) {
            out << "  layout: " << config.tags.size() << " tags; tags " << getModeName(config.tagEstimation.mode) << ", gauge "
                << (config.tagEstimation.gauge == TagGauge::AVERAGE ? "AVERAGE" : "REFERENCE_TAG (tag " +
                                                                                  std::to_string(config.tagEstimation.referenceTagID) + ")")
                << "; odometry scale " << format("%.5f", config.odometryScale) << " " << getModeName(config.odometryScaleMode)
                << "; smoother lag " << format("%.1f", config.smootherLagSeconds) << " s\n";
            for (const auto &[cameraID, camera] : config.cameras) {
                out << "  camera " << cameraID << ": mount " << formatPose(camera.robotToCamera) << "; fx " << format("%.1f", camera.intrinsics(0))
                    << ", fy " << format("%.1f", camera.intrinsics(1)) << " px; time offset " << format("%.4f", camera.timeOffsetSeconds)
                    << " s; mount " << getModeName(camera.mountMode) << ", intrinsics " << getModeName(camera.intrinsicsMode)
                    << ", time offset " << getModeName(camera.timeOffsetMode) << "\n";
            }
        }

        void describeModuleLocations(const std::vector<SwerveModuleLocation> &moduleLocations, std::ostringstream &out) {
            if (moduleLocations.empty())
                return;
            out << "  swerve modules:";
            for (const SwerveModuleLocation &location : moduleLocations)
                out << " (" << format("%.4f", location.xMeters) << ", " << format("%.4f", location.yMeters) << ")";
            out << " m\n";
        }

        void describeSegment(const LogSegment &segment, std::ostringstream &out) {
            out << segment.name << " (library " << segment.libraryVersion << ")\n";
            describeConfig(segment.config, out);
            describeModuleLocations(segment.config.swerveModuleLocations, out);
            out << "  map: " << (segment.mapText.empty() ? "none" : std::to_string(segment.mapText.size()) + " bytes") << "\n";

            double firstTimeSeconds = NAN, lastTimeSeconds = NAN, spinYawRadians = 0, spinSeconds = 0;
            size_t stepCount = 0, signalStepCount = 0, moduleReadingStepCount = 0, gyroJumpCount = 0, collisionStepCount = 0, resetCount = 0, candidateCount = 0,
                    multiTagCandidateCount = 0;
            std::map<int, size_t> frameCounts, unknownTagFrameCounts, candidateCounts;
            std::map<int, std::map<int, size_t>> tagCountsByCamera;
            for (const CycleBatch &batch : segment.batches) {
                for (const OdometryStep &step : batch.odometry) {
                    if (stepCount == 0)
                        firstTimeSeconds = step.startTimeSeconds;
                    lastTimeSeconds = step.endTimeSeconds;
                    stepCount++;
                    signalStepCount += hasQualitySignals(step) ? 1 : 0;
                    moduleReadingStepCount += step.moduleReadings.empty() ? 0 : 1;
                    gyroJumpCount += step.isGyroJump ? 1 : 0;
                    collisionStepCount += step.isCollisionDetected ? 1 : 0;
                    if (isSpinningInPlace(step)) {
                        spinYawRadians += std::abs(getYawRadians(step));
                        spinSeconds += step.endTimeSeconds - step.startTimeSeconds;
                    }
                }
                resetCount += batch.resets.size();
                for (const PoseCandidate &candidate : batch.poseCandidates) {
                    candidateCount++;
                    candidateCounts[candidate.cameraID]++;
                    multiTagCandidateCount += candidate.tagCount > 1 ? 1 : 0;
                }
                for (const TagFrame &frame : batch.tagFrames) {
                    frameCounts[frame.cameraID]++;
                    bool hasUnknownTag = false;
                    for (const TagObservation &tag : frame.tags) {
                        tagCountsByCamera[frame.cameraID][tag.tagID]++;
                        hasUnknownTag |= segment.config.tags.count(tag.tagID) == 0;
                    }
                    unknownTagFrameCounts[frame.cameraID] += hasUnknownTag ? 1 : 0;
                }
            }

            const double durationSeconds = stepCount == 0 ? 0 : lastTimeSeconds - firstTimeSeconds;
            out << "  batches: " << segment.batches.size() << "; odometry: " << stepCount << " steps";
            if (stepCount > 0) {
                out << " over " << format("%.1f", durationSeconds) << " s (" << format("%.4f", firstTimeSeconds) << " to "
                    << format("%.4f", lastTimeSeconds) << "), " << format("%.0f", durationSeconds > 0 ? stepCount / durationSeconds : 0)
                    << " per second; quality signals on " << signalStepCount << ", gyro jumps " << gyroJumpCount << ", collision steps "
                    << collisionStepCount;
                // Said only when there are any, as the swerve modules' locations are; without them, they are listed as missing below.
                if (moduleReadingStepCount > 0)
                    out << ", module readings on " << moduleReadingStepCount;
            }
            // What the odometry calibration takes: stretches of at least a quarter turn, nearly without moving.
            const std::vector<SpinStretch> stretches = findSpinStretches(segment);
            double stretchYawRadians = 0, leftYawRadians = 0, rightYawRadians = 0;
            for (const SpinStretch &stretch : stretches) {
                stretchYawRadians += std::abs(stretch.gyroYawRadians);
                (stretch.gyroYawRadians > 0 ? leftYawRadians : rightYawRadians) += std::abs(stretch.gyroYawRadians);
            }
            out << "\n  turning in place: " << format("%.2f", spinYawRadians / (2 * PI)) << " turns over " << format("%.1f", spinSeconds)
                << " s; of them, the odometry calibration uses " << stretches.size() << " stretches: " << format("%.2f", leftYawRadians / (2 * PI))
                << " turns left and " << format("%.2f", rightYawRadians / (2 * PI)) << " right\n";
            const TiltingFrames tiltingFrames = countTiltingFrames(segment);
            if (!tiltingFrames.isTiltKnown)
                out << "  tilting: unknown, as the steps do not carry the gyro's pitch and roll\n";
            else
                out << "  tilting: in " << tiltingFrames.tiltingFrameCount << " of " << tiltingFrames.frameCount
                    << " frames with tags, which a calibration leaves out\n";
            out << "  resets: " << resetCount << "; pose candidates: " << candidateCount << " (" << multiTagCandidateCount
                << " multi-tag)\n";
            if (frameCounts.empty())
                out << "  frames: none\n";
            for (const auto &[cameraID, frameCount] : frameCounts) {
                out << "  camera " << cameraID << (segment.config.cameras.count(cameraID) == 0 ? " (not in the config)" : "") << ": "
                    << frameCount << " frames with tags";
                if (unknownTagFrameCounts[cameraID] > 0)
                    out << ", " << unknownTagFrameCounts[cameraID] << " with a tag not in the layout";
                out << "; tags (frames):";
                for (const auto &[tagID, count] : tagCountsByCamera[cameraID])
                    out << " " << tagID << " (" << count << ")";
                out << "; pose candidates: " << candidateCounts[cameraID] << "\n";
            }

            out << "  missing:";
            bool isMissingAnything = false;
            const auto reportMissing = [&](const std::string &what) {
                out << (isMissingAnything ? "; " : " ") << what;
                isMissingAnything = true;
            };
            if (stepCount == 0)
                reportMissing("odometry (nothing can be calibrated)");
            else if (signalStepCount == 0)
                reportMissing("quality signals (odometry needs them, and so does --fit-noise)");
            if (stepCount > 0 && signalStepCount > 0 && (stretchYawRadians < 3 * 2 * PI || leftYawRadians == 0 || rightYawRadians == 0))
                reportMissing("turning in place, three turns or more both ways, in stretches of a quarter turn or more (odometry needs them)");
            if (stepCount > 0 && (segment.config.swerveModuleLocations.empty() || moduleReadingStepCount == 0))
                reportMissing(std::string(segment.config.swerveModuleLocations.empty() ? "module locations" : "module readings") +
                              " (only swerve needs them)");
            if (frameCounts.empty())
                reportMissing("tag frames (cameras, tags and --fit-noise need them)");
            else if (candidateCount == 0)
                reportMissing("pose candidates (cameras, robot and all start from one)");
            if (!isMissingAnything)
                out << " nothing";
            out << "\n";
        }
    }

    bool isSpinningInPlace(const OdometryStep &step) {
        const double durationSeconds = step.endTimeSeconds - step.startTimeSeconds;
        if (!(durationSeconds > 0) || step.isGyroJump || step.isCollisionDetected)
            return false;
        const double speedMetersPerSecond = std::hypot(step.motion.x(), step.motion.y()) / durationSeconds;
        const double yawRateRadiansPerSecond = std::abs(getYawRadians(step)) / durationSeconds;
        return yawRateRadiansPerSecond >= SPIN_MINIMUM_YAW_RATE_RADIANS_PER_SECOND && speedMetersPerSecond <= SPIN_MAXIMUM_SPEED_METERS_PER_SECOND;
    }

    std::string inspectSegments(const std::vector<LogSegment> &segments) {
        std::ostringstream out;
        for (const LogSegment &segment : segments) {
            describeSegment(segment, out);
            out << "\n";
        }
        return out.str();
    }
}
