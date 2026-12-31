#pragma once

#include "gtsamlocalizer/LocalizerTypes.h"

#include <gtsam/geometry/Pose3.h>

#include <deque>

namespace gtsamlocalizer {
    /**
     * The recent odometry steps, back to back in time, which give the robot's motion and its uncertainty between any two times they cover.
     * Inside a step, the motion is split assuming a constant velocity over the step.
     */
    class OdometryChain {
    public:
        /** Steps that start this close to the previous step's end are treated as continuous. */
        static constexpr double CONTINUITY_TOLERANCE_SECONDS = 1e-4;

        /**
         * Converts standard deviations to a diagonal covariance in GTSAM's tangent order {roll, pitch, yaw, x, y, z}.
         */
        static gtsam::Matrix6 toCovariance(const PoseStandardDeviations &standardDeviations);

        /**
         * Adds a step after the newest one. A step that starts after the newest step's end is stretched back to it, so the chain has no gaps.
         *
         * @param step the step, which must end after it starts
         * @return false if the step starts before the newest step's end, and was not added
         */
        bool add(const OdometryStep &step);

        bool isEmpty() const;

        double getStartTimeSeconds() const;

        double getLatestTimeSeconds() const;

        bool covers(double timeSeconds) const;

        /**
         * @return the robot's motion from the first time to the second, in the robot's frame at the first time. Both times must be covered.
         */
        gtsam::Pose3 getMotion(double fromTimeSeconds, double toTimeSeconds) const;

        /**
         * @return the covariance of {@link #getMotion} for the same times, in its tangent space. The first time must not be after the second.
         */
        gtsam::Matrix6 getMotionCovariance(double fromTimeSeconds, double toTimeSeconds) const;

        /**
         * @return the robot's average velocity over the window around the given time (as far as the odometry covers it), in its own frame,
         * in GTSAM's tangent order {angular, linear}, per second. Averaging over several steps keeps one step's noise out of it.
         */
        gtsam::Vector6 getVelocity(double timeSeconds, double halfWindowSeconds) const;

        /**
         * @return the robot's tilt at a time the steps cover, as its gyro read it: the rotation from the robot standing level to the tilted
         * one, with the same heading. Each step gives the tilt at its end, and between them it is interpolated. A step without a tilt
         * counts as level
         */
        gtsam::Rot3 getTilt(double timeSeconds) const;

        /**
         * @return how fast the tilt changes, averaged over the window around the time as {@link #getVelocity} is, as an angular velocity in
         * the tilted robot's frame, in radians per second
         */
        gtsam::Vector3 getTiltVelocity(double timeSeconds, double halfWindowSeconds) const;

        /**
         * Removes the steps that end before the given time.
         */
        void removeStepsBefore(double timeSeconds);

    private:
        struct RollAndPitch {
            double rollRadians = 0;
            double pitchRadians = 0;
        };

        struct Step {
            double startTimeSeconds;
            double endTimeSeconds;
            gtsam::Pose3 motion;
            gtsam::Matrix6 inverseAdjoint;
            gtsam::Vector6 twist;
            gtsam::Matrix6 covariance;
            RollAndPitch startTilt;
            RollAndPitch endTilt;
        };

        /**
         * @return the index of the step that contains the time, where a step contains its start but not its end, except for the newest step
         */
        size_t findStepIndex(double timeSeconds) const;

        /**
         * Calls the consumer with each part of a step between the two times, in order, with the part's twist and the fraction of the step it covers.
         */
        template<typename Consumer>
        void forEachStepPart(double fromTimeSeconds, double toTimeSeconds, Consumer consumer) const;

        std::deque<Step> steps;
    };
}
