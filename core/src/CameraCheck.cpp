#include "gtsamlocalizer/CameraCheck.h"
#include <Eigen/LU>
#include <algorithm>
#include <cmath>

namespace gtsamlocalizer {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        constexpr double RADIANS_PER_DEGREE = PI / 180;

        /** One frame per camera and this long is enough: the errors of frames that follow each other are mostly the same. */
        constexpr double FRAME_INTERVAL_SECONDS = 0.1;
        constexpr double ODOMETRY_HISTORY_SECONDS = 0.4;
        constexpr double RESET_TIME_TOLERANCE_SECONDS = 1e-4;

        /** The newest measurements that are judged together, and the longest time they may span. */
        constexpr size_t JUDGED_MEASUREMENTS = 12;
        constexpr double MAXIMUM_JUDGED_SECONDS = 3;
        /** A turn counts from this angle, when its chi-square (3 degrees of freedom) is above the limit. */
        constexpr double MINIMUM_TURN_RADIANS = 1.8 * RADIANS_PER_DEGREE;
        constexpr double MINIMUM_CHI_SQUARE = 16;
        /** ...and above this one with any single tag allowed to have moved, so that a tag somebody pushed is not taken for a turned camera. */
        constexpr double MINIMUM_CHI_SQUARE_WITH_A_MOVED_TAG = 3;
        /** This share of the measurements must show the turn, each by at least the second share of it. */
        constexpr double MINIMUM_AGREEING_WEIGHT = 0.8;
        constexpr double MINIMUM_AGREEMENT = 0.4;
        /** After a turn is taken out, the corners must fit about as well as usual: a tag that moved, or a misread one, does not fit. */
        constexpr double MAXIMUM_MISFIT_RATIO = 2;
        /** A turn is reported when this many judgements in a row, each with one newer frame, find it: a hit lasts, and chance does not. */
        constexpr int MINIMUM_JUDGEMENTS = 5;
        /** A camera that was turned is back to normal when it is under this share of the smallest turn. */
        constexpr double BACK_TO_NORMAL = 0.5;
        /** Cameras whose turns differ by less than this share turned together: the robot itself is tilted, or the gyro jumped. */
        constexpr double SHARED_TURN_DIFFERENCE = 0.5;
        constexpr double MAXIMUM_SHARED_AGE_SECONDS = 1;

        /** How far off a tag of the layout usually is, and how far one that was pushed. */
        constexpr double TAG_ANGLE_RADIANS = 1 * RADIANS_PER_DEGREE, TAG_POSITION_METERS = 0.02;
        constexpr double MOVED_TAG_ANGLE_RADIANS = 5 * RADIANS_PER_DEGREE, MOVED_TAG_POSITION_METERS = 0.1;
        /** The robot's own small tilt, the gyro's drift (per square root of a second), and an error of the frames' times. */
        constexpr double TILT_RADIANS = 0.15 * RADIANS_PER_DEGREE;
        constexpr double GYRO_DRIFT_RADIANS = 0.15 * RADIANS_PER_DEGREE;
        constexpr double TIMING_SECONDS = 0.006;
        /** The localizer's position may be wrong by this much, so the frame's angle hardly depends on it. */
        constexpr double POSITION_METERS = 0.5;
        /** The heading at the start may be anything near the reset's: it is learned from the first frames. */
        constexpr double START_HEADING_RADIANS = 20 * RADIANS_PER_DEGREE;
        /** An odometry step whose yaw is this uncertain bridges a gap: the heading after it is unknown. */
        constexpr double MAXIMUM_YAW_STANDARD_DEVIATION_RADIANS = 0.05;

        /** Measurements that follow each other share this part of their errors, as if there were this many times fewer. */
        constexpr double REPEATED_MEASUREMENTS = 4;
        /** A measurement whose chi-square is above this is not learned from, nor any while the newest ones are above the second. */
        constexpr double MAXIMUM_LEARNED_CHI_SQUARE = 16;
        constexpr double DOUBTFUL_CHI_SQUARE = 8;
        constexpr double MISFIT_LEARNING_RATE = 0.03;
        /** A measurement less certain than this says nothing. */
        constexpr double MAXIMUM_MEASUREMENT_RADIANS = 8 * RADIANS_PER_DEGREE;
        constexpr double MINIMUM_WEIGHT_RADIANS = 0.3 * RADIANS_PER_DEGREE;

        /** The solve of a frame: the corners' errors, in standard deviations, are limited loosely first, for a turn of many degrees. */
        constexpr double CORNER_LIMITS[] = {40, 6};
        constexpr double MAXIMUM_CORNER_ERROR = 700;
        constexpr double MINIMUM_CORNER_DEPTH_METERS = 0.1;

        double square(double value) {
            return value * value;
        }

        Eigen::Matrix3d symmetrize(const Eigen::Matrix3d &matrix) {
            return 0.5 * (matrix + matrix.transpose());
        }

        gtsam::Matrix6 createPoseCovariance(double angleStandardDeviation, double positionStandardDeviation) {
            gtsam::Matrix6 covariance = gtsam::Matrix6::Zero();
            covariance.diagonal() << gtsam::Vector3::Constant(square(angleStandardDeviation)), gtsam::Vector3::Constant(square(positionStandardDeviation));
            return covariance;
        }
    }

    CameraCheck::Camera::Camera(const CameraConfig &config) : config(&config), model(config.intrinsics) {
    }

    CameraCheck::CameraCheck(const LocalizerConfig &config) : config(config) {
        for (const auto &[cameraID, camera] : this->config.cameras)
            cameras.emplace(cameraID, Camera(camera));
        for (const auto &[tagID, tag] : this->config.tags)
            tagErrors[tagID].covariance = createPoseCovariance(TAG_ANGLE_RADIANS, TAG_POSITION_METERS);
    }

    void CameraCheck::process(const CycleBatch &batch, const CycleResult &result) {
        // A reset or a corrected heading moves the heading the cameras are compared with.
        const bool isHeadingCorrected = std::any_of(result.reinitEvents.begin(), result.reinitEvents.end(),
                                                    [](const ReinitEvent &event) { return event.isHeadingCorrected; });
        if (!batch.resets.empty() || isHeadingCorrected)
            startOver();
        for (const PoseReset &reset : batch.resets)
            newestResetTimeSeconds = std::max(newestResetTimeSeconds, reset.timeSeconds);
        for (const OdometryStep &step : batch.odometry)
            addOdometry(step);
        if (!result.hasPose)
            return;
        if (odometryPoses.empty()) {
            if (result.poseTimeSeconds >= newestResetTimeSeconds - RESET_TIME_TOLERANCE_SECONDS)
                start(result.poseTimeSeconds, result.fieldToRobot);
            return;
        }
        positionOffset = result.fieldToRobot.translation() - getOdometryPose(result.poseTimeSeconds).translation();
        for (const TagFrame &frame : batch.tagFrames)
            addFrame(frame);
    }

    void CameraCheck::startOver() {
        newestResetTimeSeconds = -std::numeric_limits<double>::infinity();
        odometryPoses.clear();
    }

    std::vector<TurnedCamera> CameraCheck::getTurnedCameras() const {
        std::vector<TurnedCamera> turnedCameras;
        for (const auto &[cameraID, camera] : cameras) {
            if (!camera.isTurned)
                continue;
            bool isShared = false;
            for (const auto &[otherID, other] : cameras)
                isShared = isShared || (otherID != cameraID && !other.measurements.empty() &&
                                        std::abs(other.measurements.back().timeSeconds - camera.measurements.back().timeSeconds) < MAXIMUM_SHARED_AGE_SECONDS &&
                                        (other.turn - camera.turn).norm() < SHARED_TURN_DIFFERENCE * camera.turn.norm());
            if (!isShared)
                turnedCameras.push_back({cameraID, camera.turn.norm()});
        }
        return turnedCameras;
    }

    void CameraCheck::start(double timeSeconds, const gtsam::Pose3 &fieldToRobot) {
        odometryPoses = {{timeSeconds, fieldToRobot}};
        for (auto &[cameraID, camera] : cameras) {
            const PoseStandardDeviations &mount = camera.config->mountPriorStandardDeviations;
            const bool isFirstStart = camera.usualCovariance.isZero(0);
            if (isFirstStart)
                camera.usualCovariance.diagonal() << square(mount.roll), square(mount.pitch), square(mount.yaw);
            // What is known about the camera's tilt stays; a turn about the vertical cannot be told from the new heading.
            const Eigen::Vector3d vertical = camera.config->robotToCamera.rotation().matrix().transpose().col(2);
            camera.usualCovariance += square(START_HEADING_RADIANS) * vertical * vertical.transpose();
            camera.usualTimeSeconds = timeSeconds;
            camera.nextFrameTimeSeconds = timeSeconds;
            camera.measurements.clear();
            camera.turn.setZero();
            camera.isTurned = false;
            camera.turnedJudgementCount = 0;
            camera.isInDoubt = false;
        }
    }

    void CameraCheck::addOdometry(const OdometryStep &step) {
        if (odometryPoses.empty() || step.endTimeSeconds <= odometryPoses.back().first)
            return;
        if (step.standardDeviations.yaw > MAXIMUM_YAW_STANDARD_DEVIATION_RADIANS) {
            startOver();
            return;
        }
        odometryPoses.emplace_back(step.endTimeSeconds, odometryPoses.back().second * step.motion);
        while (odometryPoses.size() > 2 && odometryPoses[1].first < step.endTimeSeconds - ODOMETRY_HISTORY_SECONDS)
            odometryPoses.pop_front();
    }

    void CameraCheck::addFrame(const TagFrame &frame) {
        const auto found = cameras.find(frame.cameraID);
        if (found == cameras.end())
            return;
        Camera &camera = found->second;
        AngleMeasurement measurement;
        measurement.timeSeconds = frame.captureTimeSeconds + camera.config->timeOffsetSeconds;
        if (measurement.timeSeconds < camera.nextFrameTimeSeconds || measurement.timeSeconds < odometryPoses.front().first)
            return;
        if (!measure(camera, frame, measurement))
            return;

        camera.nextFrameTimeSeconds = measurement.timeSeconds + FRAME_INTERVAL_SECONDS;
        camera.measurements.push_back(measurement);
        while (camera.measurements.size() > JUDGED_MEASUREMENTS) {
            if (!camera.isInDoubt && !camera.isTurned)
                learn(camera, camera.measurements.front());
            camera.measurements.pop_front();
        }
        judge(camera);
    }

    bool CameraCheck::measure(const Camera &camera, const TagFrame &frame, AngleMeasurement &measurement) const {
        struct SeenTag {
            gtsam::Matrix6 information;
            Eigen::Matrix3d cameraToTagRotation;
            Eigen::Vector3d cameraToTag;
        };
        std::array<SeenTag, MAXIMUM_TAGS_PER_FRAME> seenTags;
        const gtsam::Pose3 odometryPose = getOdometryPose(measurement.timeSeconds);
        const gtsam::Pose3 robotToCamera = frame.robotToCamera.value_or(camera.config->robotToCamera);
        const gtsam::Pose3 expectedPose = gtsam::Pose3(odometryPose.rotation(), odometryPose.translation() + positionOffset) * robotToCamera;
        const Eigen::Matrix3d opticalRotation = CameraModel::getCameraToOpticalRotation();
        gtsam::Pose3 shift(gtsam::Rot3::Expmap(camera.measurements.empty() ? camera.usualAngle : camera.measurements.back().angle), gtsam::Point3(0, 0, 0));
        gtsam::Matrix6 covariance;
        double squaredError = 0;
        for (const double cornerLimit : CORNER_LIMITS) {
            gtsam::Matrix6 information = gtsam::Matrix6::Zero();
            information.diagonal().tail<3>().setConstant(1 / square(POSITION_METERS));
            gtsam::Vector6 gradient = gtsam::Vector6::Zero();
            squaredError = 0;
            measurement.tagCount = 0;
            const gtsam::Pose3 cameraPose = expectedPose * shift;
            const Eigen::Matrix3d fieldToCameraAxes = cameraPose.rotation().matrix().transpose();
            for (const TagObservation &tag : frame.tags) {
                if (measurement.tagCount == MAXIMUM_TAGS_PER_FRAME)
                    break;
                const auto knownTag = config.tags.find(tag.tagID);
                if (knownTag == config.tags.end())
                    continue;
                SeenTag &seenTag = seenTags[measurement.tagCount];
                seenTag.cameraToTagRotation = fieldToCameraAxes * knownTag->second.fieldToTag.rotation().matrix();
                seenTag.cameraToTag = fieldToCameraAxes * (knownTag->second.fieldToTag.translation() - cameraPose.translation());
                const Eigen::Vector3d left = seenTag.cameraToTagRotation.col(1) * knownTag->second.sizeMeters / 2;
                const Eigen::Vector3d up = seenTag.cameraToTagRotation.col(2) * knownTag->second.sizeMeters / 2;
                const Eigen::Vector3d corners[4] = {seenTag.cameraToTag - left - up, seenTag.cameraToTag + left - up,
                                                    seenTag.cameraToTag + left + up, seenTag.cameraToTag - left + up};
                Eigen::Matrix<double, 8, 6> jacobian;
                Eigen::Matrix<double, 8, 1> residual;
                bool isVisible = true;
                for (int i = 0; i < 4 && isVisible; i++) {
                    const Eigen::Vector3d opticalPoint = opticalRotation * corners[i];
                    isVisible = opticalPoint.z() > MINIMUM_CORNER_DEPTH_METERS;
                    if (!isVisible)
                        break;
                    CameraModel::PointJacobian projectionJacobian;
                    const Eigen::Vector2d detected(tag.cornersPixels[2 * i], tag.cornersPixels[2 * i + 1]);
                    const Eigen::Vector2d error = (detected - camera.model.project(opticalPoint, &projectionJacobian)) / camera.config->pixelStandardDeviation;
                    isVisible = error.squaredNorm() < square(MAXIMUM_CORNER_ERROR); // false for NaN too
                    const double weight = std::sqrt(std::min(1.0, cornerLimit / std::max(error.norm(), 1e-9)));
                    const Eigen::Matrix<double, 2, 3> pointJacobian = weight / camera.config->pixelStandardDeviation * projectionJacobian * opticalRotation;
                    jacobian.block<2, 3>(2 * i, 0) = pointJacobian * gtsam::skewSymmetric(corners[i]);
                    jacobian.block<2, 3>(2 * i, 3) = -pointJacobian;
                    residual.segment<2>(2 * i) = weight * error;
                }
                if (!isVisible)
                    continue;
                seenTag.information.noalias() = jacobian.transpose() * jacobian;
                information += seenTag.information;
                gradient.noalias() += jacobian.transpose() * residual;
                squaredError += residual.squaredNorm();
                measurement.tagIDs[measurement.tagCount++] = tag.tagID;
            }
            if (measurement.tagCount == 0)
                return false;
            covariance = information.inverse();
            const gtsam::Vector6 step = covariance * gradient;
            squaredError -= gradient.dot(step);
            shift = shift * gtsam::Pose3::Expmap(step);
        }

        measurement.angle = gtsam::Rot3::Logmap(shift.rotation());
        measurement.misfit = std::sqrt(std::max(0.0, squaredError) / (8 * measurement.tagCount - 6));
        const double timeBefore = odometryPoses.back().first - FRAME_INTERVAL_SECONDS;
        const double turnRate = std::abs(getOdometryPose(timeBefore).rotation().between(odometryPoses.back().second.rotation()).yaw()) / FRAME_INTERVAL_SECONDS;
        measurement.covariance = covariance.topLeftCorner<3, 3>() * std::clamp(square(measurement.misfit), 1.0, 4.0);
        measurement.covariance.diagonal().array() += square(TILT_RADIANS) + (square(TIMING_SECONDS) + square(camera.config->captureTimeStandardDeviationSeconds)) * square(turnRate);
        if (!measurement.angle.allFinite() || !(measurement.covariance.trace() < square(MAXIMUM_MEASUREMENT_RADIANS)))
            return false;
        // A tag that is not where the layout says looks like a camera that moved the other way.
        for (int i = 0; i < measurement.tagCount; i++) {
            const Matrix36 effect = covariance.topRows<3>() * seenTags[i].information;
            Matrix36 tagJacobian;
            tagJacobian.leftCols<3>() = -(effect.leftCols<3>() + effect.rightCols<3>() * gtsam::skewSymmetric(seenTags[i].cameraToTag)) * seenTags[i].cameraToTagRotation;
            tagJacobian.rightCols<3>() = -effect.rightCols<3>() * seenTags[i].cameraToTagRotation;
            measurement.tagJacobians[i] = tagJacobian;
        }
        return true;
    }

    Eigen::Vector3d CameraCheck::calculateUsualAngle(const Camera &camera, const AngleMeasurement &measurement) const {
        Eigen::Vector3d angle = camera.usualAngle;
        for (int i = 0; i < measurement.tagCount; i++)
            angle += measurement.tagJacobians[i] * tagErrors.at(measurement.tagIDs[i]).error;
        return angle;
    }

    /**
     * A Kalman update of the camera's usual angle and of the tags' errors, which leaves out how they go together.
     */
    void CameraCheck::learn(Camera &camera, const AngleMeasurement &measurement) {
        camera.usualCovariance.diagonal().array() += square(GYRO_DRIFT_RADIANS) * std::max(0.0, measurement.timeSeconds - camera.usualTimeSeconds);
        camera.usualTimeSeconds = measurement.timeSeconds;
        const Eigen::Vector3d difference = measurement.angle - calculateUsualAngle(camera, measurement);
        Eigen::Matrix3d knownCovariance = camera.usualCovariance;
        for (int i = 0; i < measurement.tagCount; i++)
            knownCovariance += measurement.tagJacobians[i] * tagErrors.at(measurement.tagIDs[i]).covariance * measurement.tagJacobians[i].transpose();
        const Eigen::Matrix3d measuredInformation = (knownCovariance + measurement.covariance).inverse();
        if (!(difference.dot(measuredInformation * difference) < MAXIMUM_LEARNED_CHI_SQUARE))
            return;

        const Eigen::Matrix3d information = (knownCovariance + REPEATED_MEASUREMENTS * measurement.covariance).inverse();
        const Eigen::Matrix3d gain = camera.usualCovariance * information;
        camera.usualAngle += gain * difference;
        camera.usualCovariance = symmetrize(camera.usualCovariance - gain * camera.usualCovariance);
        camera.usualMisfit += MISFIT_LEARNING_RATE * (measurement.misfit - camera.usualMisfit);
        for (int i = 0; i < measurement.tagCount; i++) {
            TagError &tag = tagErrors.at(measurement.tagIDs[i]);
            const Eigen::Matrix<double, 6, 3> crossCovariance = tag.covariance * measurement.tagJacobians[i].transpose();
            tag.error += crossCovariance * information * difference;
            const gtsam::Matrix6 covariance = tag.covariance - crossCovariance * information * crossCovariance.transpose();
            tag.covariance = 0.5 * (covariance + covariance.transpose());
        }
    }

    void CameraCheck::judge(Camera &camera) const {
        const std::deque<AngleMeasurement> &measurements = camera.measurements;
        const double newestTimeSeconds = measurements.back().timeSeconds;
        if (measurements.size() < JUDGED_MEASUREMENTS || newestTimeSeconds - measurements.front().timeSeconds > MAXIMUM_JUDGED_SECONDS) {
            camera.isInDoubt = false;
            return; // too few new frames to change the judgement
        }

        // The better its tags are known, the more a measurement counts.
        std::array<Eigen::Vector3d, JUDGED_MEASUREMENTS> differences;
        std::array<double, JUDGED_MEASUREMENTS> weights;
        double totalWeight = 0;
        for (size_t i = 0; i < JUDGED_MEASUREMENTS; i++) {
            const AngleMeasurement &measurement = measurements[i];
            differences[i] = measurement.angle - calculateUsualAngle(camera, measurement);
            double variance = measurement.covariance.trace() + square(MINIMUM_WEIGHT_RADIANS);
            for (int j = 0; j < measurement.tagCount; j++)
                variance += (measurement.tagJacobians[j] * tagErrors.at(measurement.tagIDs[j]).covariance).cwiseProduct(measurement.tagJacobians[j]).sum();
            weights[i] = 1 / variance;
            totalWeight += weights[i];
        }

        // A tag's error is the same in every measurement, so it does not average out, while the frames' own errors do.
        Eigen::Vector3d turn = Eigen::Vector3d::Zero();
        Eigen::Matrix3d covariance = camera.usualCovariance;
        covariance.diagonal().array() += square(GYRO_DRIFT_RADIANS) * std::max(0.0, newestTimeSeconds - camera.usualTimeSeconds);
        double misfit = 0;
        int tagCount = 0;
        std::array<int, MAXIMUM_TAGS_PER_CAMERA> tagIDs;
        std::array<Matrix36, MAXIMUM_TAGS_PER_CAMERA> tagJacobians;
        for (size_t i = 0; i < JUDGED_MEASUREMENTS; i++) {
            const AngleMeasurement &measurement = measurements[i];
            weights[i] /= totalWeight;
            turn += weights[i] * differences[i];
            covariance += square(weights[i]) * REPEATED_MEASUREMENTS * measurement.covariance;
            misfit += weights[i] * measurement.misfit;
            for (int j = 0; j < measurement.tagCount; j++) {
                const int index = static_cast<int>(std::find(tagIDs.begin(), tagIDs.begin() + tagCount, measurement.tagIDs[j]) - tagIDs.begin());
                if (index == MAXIMUM_TAGS_PER_CAMERA)
                    continue;
                if (index == tagCount) {
                    tagIDs[tagCount] = measurement.tagIDs[j];
                    tagJacobians[tagCount++].setZero();
                }
                tagJacobians[index] += weights[i] * measurement.tagJacobians[j];
            }
        }
        for (int i = 0; i < tagCount; i++)
            covariance += tagJacobians[i] * tagErrors.at(tagIDs[i]).covariance * tagJacobians[i].transpose();

        const double angle = turn.norm(), chiSquare = turn.dot(covariance.inverse() * turn);
        camera.turn = camera.config->robotToCamera.rotation().matrix() * turn;
        camera.isInDoubt = !(chiSquare < DOUBTFUL_CHI_SQUARE);
        if (camera.isTurned) {
            camera.isTurned = angle > BACK_TO_NORMAL * MINIMUM_TURN_RADIANS;
            return;
        }
        const int previousJudgementCount = camera.turnedJudgementCount;
        camera.turnedJudgementCount = 0;
        if (!(angle > MINIMUM_TURN_RADIANS && chiSquare > MINIMUM_CHI_SQUARE) || misfit > MAXIMUM_MISFIT_RATIO * std::max(1.0, camera.usualMisfit))
            return;
        double agreeingWeight = 0;
        for (size_t i = 0; i < JUDGED_MEASUREMENTS; i++)
            if (turn.dot(differences[i]) > MINIMUM_AGREEMENT * square(angle))
                agreeingWeight += weights[i];
        if (agreeingWeight < MINIMUM_AGREEING_WEIGHT)
            return;
        const gtsam::Matrix6 movedTagCovariance = createPoseCovariance(MOVED_TAG_ANGLE_RADIANS, MOVED_TAG_POSITION_METERS);
        for (int i = 0; i < tagCount; i++) {
            const Eigen::Matrix3d withMovedTag = covariance + tagJacobians[i] * movedTagCovariance * tagJacobians[i].transpose();
            if (!(turn.dot(withMovedTag.inverse() * turn) > MINIMUM_CHI_SQUARE_WITH_A_MOVED_TAG))
                return;
        }
        camera.turnedJudgementCount = previousJudgementCount + 1;
        camera.isTurned = camera.turnedJudgementCount >= MINIMUM_JUDGEMENTS;
        if (camera.isTurned)
            camera.turnedJudgementCount = 0;
    }

    gtsam::Pose3 CameraCheck::getOdometryPose(double timeSeconds) const {
        size_t next = odometryPoses.size() - 1;
        while (next > 0 && odometryPoses[next - 1].first > timeSeconds)
            next--;
        if (next == 0)
            return odometryPoses.front().second;
        const auto &[startTimeSeconds, startPose] = odometryPoses[next - 1];
        const auto &[endTimeSeconds, endPose] = odometryPoses[next];
        const double share = std::clamp((timeSeconds - startTimeSeconds) / (endTimeSeconds - startTimeSeconds), 0.0, 1.0);
        return gtsam::Pose3(startPose.rotation() * gtsam::Rot3::Expmap(share * gtsam::Rot3::Logmap(startPose.rotation().between(endPose.rotation()))),
                            startPose.translation() + share * (endPose.translation() - startPose.translation()));
    }
}
