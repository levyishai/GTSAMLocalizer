#include "gtsamlocalizer/OdometryChain.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gtsamlocalizer {
    gtsam::Matrix6 OdometryChain::toCovariance(const PoseStandardDeviations &standardDeviations) {
        const gtsam::Vector6 variances = gtsam::Vector6(
                standardDeviations.roll, standardDeviations.pitch, standardDeviations.yaw,
                standardDeviations.x, standardDeviations.y, standardDeviations.z).cwiseAbs2();
        return variances.asDiagonal();
    }

    bool OdometryChain::add(const OdometryStep &step) {
        double startTimeSeconds = step.startTimeSeconds;
        if (!steps.empty()) {
            if (startTimeSeconds < getLatestTimeSeconds() - CONTINUITY_TOLERANCE_SECONDS)
                return false;
            startTimeSeconds = getLatestTimeSeconds();
        }
        if (step.endTimeSeconds <= startTimeSeconds)
            return false;

        const bool isTiltKnown = std::isfinite(step.gyroRollRadians) && std::isfinite(step.gyroPitchRadians);
        const RollAndPitch endTilt = isTiltKnown ? RollAndPitch{step.gyroRollRadians, step.gyroPitchRadians} : RollAndPitch();
        const RollAndPitch startTilt = steps.empty() ? endTilt : steps.back().endTilt;
        steps.push_back({startTimeSeconds, step.endTimeSeconds, step.motion, step.motion.inverse().AdjointMap(),
                         gtsam::Pose3::Logmap(step.motion), toCovariance(step.standardDeviations), startTilt, endTilt});
        return true;
    }

    bool OdometryChain::isEmpty() const {
        return steps.empty();
    }

    double OdometryChain::getStartTimeSeconds() const {
        return steps.front().startTimeSeconds;
    }

    double OdometryChain::getLatestTimeSeconds() const {
        return steps.back().endTimeSeconds;
    }

    bool OdometryChain::covers(double timeSeconds) const {
        return !steps.empty() && timeSeconds >= getStartTimeSeconds() && timeSeconds <= getLatestTimeSeconds();
    }

    gtsam::Pose3 OdometryChain::getMotion(double fromTimeSeconds, double toTimeSeconds) const {
        if (fromTimeSeconds > toTimeSeconds)
            return getMotion(toTimeSeconds, fromTimeSeconds).inverse();

        gtsam::Pose3 motion;
        forEachStepPart(fromTimeSeconds, toTimeSeconds, [&motion](const Step &step, double fraction) {
            motion = motion * (fraction == 1.0 ? step.motion : gtsam::Pose3::Expmap(step.twist * fraction));
        });
        return motion;
    }

    /**
     * Each step part adds its own covariance, scaled by the fraction of the step it covers, since the noise grows with time.
     * The covariance gathered so far was expressed at the end of the previous part, so it is moved to the end of the new part with the
     * adjoint of the new part's inverse motion before adding the new part's covariance.
     */
    gtsam::Matrix6 OdometryChain::getMotionCovariance(double fromTimeSeconds, double toTimeSeconds) const {
        gtsam::Matrix6 covariance = gtsam::Matrix6::Zero();
        gtsam::Matrix6 movedCovariance;
        forEachStepPart(fromTimeSeconds, toTimeSeconds, [&covariance, &movedCovariance](const Step &step, double fraction) {
            // A whole step has its adjoint stored; a part of one needs the adjoint of the part's own motion.
            const bool isWholeStep = fraction == 1.0;
            gtsam::Matrix6 partInverseAdjoint;
            if (!isWholeStep)
                partInverseAdjoint = gtsam::Pose3::Expmap(step.twist * fraction).inverse().AdjointMap();
            const gtsam::Matrix6 &inverseAdjoint = isWholeStep ? step.inverseAdjoint : partInverseAdjoint;
            movedCovariance.noalias() = inverseAdjoint * covariance;
            covariance.noalias() = movedCovariance * inverseAdjoint.transpose() + step.covariance * fraction;
        });
        return covariance;
    }

    gtsam::Vector6 OdometryChain::getVelocity(double timeSeconds, double halfWindowSeconds) const {
        const double fromTimeSeconds = std::max(getStartTimeSeconds(), timeSeconds - halfWindowSeconds);
        const double toTimeSeconds = std::min(getLatestTimeSeconds(), timeSeconds + halfWindowSeconds);
        if (!(toTimeSeconds - fromTimeSeconds > CONTINUITY_TOLERANCE_SECONDS)) {
            const Step &step = steps[findStepIndex(timeSeconds)];
            return step.twist / (step.endTimeSeconds - step.startTimeSeconds);
        }
        return gtsam::Pose3::Logmap(getMotion(fromTimeSeconds, toTimeSeconds)) / (toTimeSeconds - fromTimeSeconds);
    }

    gtsam::Rot3 OdometryChain::getTilt(double timeSeconds) const {
        const Step &step = steps[findStepIndex(timeSeconds)];
        const double fraction = (timeSeconds - step.startTimeSeconds) / (step.endTimeSeconds - step.startTimeSeconds);
        const auto interpolate = [fraction](double start, double end) {
            return start + fraction * (end - start);
        };
        return gtsam::Rot3::RzRyRx(interpolate(step.startTilt.rollRadians, step.endTilt.rollRadians),
                                   interpolate(step.startTilt.pitchRadians, step.endTilt.pitchRadians), 0);
    }

    gtsam::Vector3 OdometryChain::getTiltVelocity(double timeSeconds, double halfWindowSeconds) const {
        const double fromTimeSeconds = std::max(getStartTimeSeconds(), timeSeconds - halfWindowSeconds);
        const double toTimeSeconds = std::min(getLatestTimeSeconds(), timeSeconds + halfWindowSeconds);
        if (!(toTimeSeconds - fromTimeSeconds > CONTINUITY_TOLERANCE_SECONDS))
            return gtsam::Vector3::Zero();
        return gtsam::Rot3::Logmap(getTilt(fromTimeSeconds).between(getTilt(toTimeSeconds))) / (toTimeSeconds - fromTimeSeconds);
    }

    void OdometryChain::removeStepsBefore(double timeSeconds) {
        while (steps.size() > 1 && steps.front().endTimeSeconds < timeSeconds)
            steps.pop_front();
    }

    size_t OdometryChain::findStepIndex(double timeSeconds) const {
        if (!covers(timeSeconds))
            throw std::out_of_range("OdometryChain: the time " + std::to_string(timeSeconds) + " is not covered by odometry");

        const auto firstStepEndingAfter = std::upper_bound(steps.begin(), steps.end(), timeSeconds, [](double time, const Step &step) {
            return time < step.endTimeSeconds;
        });
        if (firstStepEndingAfter == steps.end())
            return steps.size() - 1;
        return static_cast<size_t>(firstStepEndingAfter - steps.begin());
    }

    template<typename Consumer>
    void OdometryChain::forEachStepPart(double fromTimeSeconds, double toTimeSeconds, Consumer consumer) const {
        if (fromTimeSeconds == toTimeSeconds)
            return;
        if (!covers(toTimeSeconds))
            throw std::out_of_range("OdometryChain: the time " + std::to_string(toTimeSeconds) + " is not covered by odometry");

        for (size_t i = findStepIndex(fromTimeSeconds); i < steps.size(); i++) {
            const Step &step = steps[i];
            const double partStartSeconds = std::max(step.startTimeSeconds, fromTimeSeconds);
            const double partEndSeconds = std::min(step.endTimeSeconds, toTimeSeconds);
            if (partEndSeconds > partStartSeconds) {
                const bool isFullStep = partStartSeconds == step.startTimeSeconds && partEndSeconds == step.endTimeSeconds;
                const double fraction = isFullStep ? 1.0 : (partEndSeconds - partStartSeconds) / (step.endTimeSeconds - step.startTimeSeconds);
                consumer(step, fraction);
            }
            if (step.endTimeSeconds >= toTimeSeconds)
                return;
        }
    }
}
