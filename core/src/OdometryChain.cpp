#include "gtsamlocalizer/OdometryChain.h"

#include <algorithm>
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

        steps.push_back({startTimeSeconds, step.endTimeSeconds, gtsam::Pose3::Logmap(step.motion), toCovariance(step.standardDeviations)});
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
        forEachStepPart(fromTimeSeconds, toTimeSeconds, [&motion](const gtsam::Vector6 &twist, double fraction, const gtsam::Matrix6 &) {
            motion = motion * gtsam::Pose3::Expmap(twist * fraction);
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
        forEachStepPart(fromTimeSeconds, toTimeSeconds, [&covariance](const gtsam::Vector6 &twist, double fraction, const gtsam::Matrix6 &stepCovariance) {
            const gtsam::Matrix6 adjoint = gtsam::Pose3::Expmap(twist * fraction).inverse().AdjointMap();
            covariance = adjoint * covariance * adjoint.transpose() + stepCovariance * fraction;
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
            if (partEndSeconds > partStartSeconds)
                consumer(step.twist, (partEndSeconds - partStartSeconds) / (step.endTimeSeconds - step.startTimeSeconds), step.covariance);
            if (step.endTimeSeconds >= toTimeSeconds)
                return;
        }
    }
}
