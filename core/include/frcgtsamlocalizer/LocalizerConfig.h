#pragma once

#include "frcgtsamlocalizer/CameraModel.h"

#include <gtsam/geometry/Pose3.h>

#include <map>

namespace frcgtsamlocalizer {
    /**
     * Whether a quantity is a known constant, or a variable the solver estimates with a prior around its configured value.
     * Every quantity defaults to FIXED, so turning one switch on never changes anything else.
     */
    enum class EstimationMode {
        FIXED,
        ESTIMATE
    };

    struct TagConfig {
        gtsam::Pose3 fieldToTag;
        double sizeMeters = 6.5 * 0.0254;
    };

    struct CameraConfig {
        /**
         * The camera's pose relative to the robot, in WPILib's camera frame (x forward, y left, z up), like the transforms in robot code.
         */
        gtsam::Pose3 robotToCamera;
        CameraModel::Intrinsics intrinsics = CameraModel::Intrinsics::Zero();
        double pixelStandardDeviation = 1.0;
        EstimationMode mountMode = EstimationMode::FIXED;
        EstimationMode intrinsicsMode = EstimationMode::FIXED;
        EstimationMode timeOffsetMode = EstimationMode::FIXED;
        double timeOffsetSeconds = 0;
    };

    /**
     * Every setting of the localizer. All of them are plain numbers with starting values from the spec, to be tuned from logs.
     */
    struct LocalizerConfig {
        std::map<int, TagConfig> tags;
        int anchorTagID = 8;
        EstimationMode tagMode = EstimationMode::FIXED;
        EstimationMode odometryScaleMode = EstimationMode::FIXED;

        std::map<int, CameraConfig> cameras;

        /** The field's size, from the tag layout. The defaults are the 2026 field. */
        double fieldLengthMeters = 16.541;
        double fieldWidthMeters = 8.069;

        /** Robot poses are created on a fixed time grid at this rate. */
        double poseKeyRateHertz = 50;
        /** How far back in time the smoother keeps robot poses. Older frames are rejected. */
        double smootherLagSeconds = 2.0;
        /** The smoother relinearizes after this many updates. */
        int relinearizeSkip = 10;
        /** The pose covariance is recalculated at most this often, in robot time, because it costs solver time. */
        double covarianceIntervalSeconds = 0.1;

        /** Pixel error, in standard deviations, after which the robust loss stops growing quadratically. */
        double huberThreshold = 1.345;
        /** A frame is rejected when its chi-square value is above this quantile of its chi-square distribution. */
        double frameGateProbability = 0.999;
        /** A frame captured more than this long after the newest odometry waits for odometry. Later than that, it is rejected. */
        double maximumFrameWaitSeconds = 0.1;

        /** The flat floor: tight standard deviations on the robot's height, roll and pitch. */
        double planarHeightStandardDeviationMeters = 0.001;
        double planarTiltStandardDeviationRadians = 0.001;

        /** Health becomes DEGRADED after this long without an accepted tag frame, and LOST after the second limit. */
        double degradedAfterSeconds = 1.5;
        double lostAfterSeconds = 5.0;

        /** Inputs above these limits are treated as invalid and dropped. */
        double maximumOdometryStepSeconds = 0.5;
        double maximumOdometryStepMeters = 1.0;
        double maximumOdometryStepRadians = 1.0;
        double maximumAbsolutePixel = 100000;
        double maximumAbsoluteFieldCoordinateMeters = 100;

        /**
         * Input standard deviations are limited to this range, which keeps the solver well conditioned. Larger values mean "unknown"
         * anyway, and no sensor is more precise than the smaller one.
         */
        double minimumStandardDeviation = 1e-6;
        double maximumStandardDeviation = 1e3;

        /**
         * A gap between odometry steps up to this long, for example from a CAN dropout or a dropped over-long step, is bridged by a step that
         * says the robot may have moved as far as it can in the gap. A longer jump of the odometry time, forwards or backwards, that the next
         * step confirms is a clock change: it cannot be joined to the history, so the graph starts over without a pose. A lone step that far
         * from the rest is a bad sample, and is dropped.
         */
        double maximumOdometryGapSeconds = 2.0;
        /** How far the robot can move during an odometry gap. */
        double maximumSpeedMetersPerSecond = 6.0;
        double maximumAngularSpeedRadiansPerSecond = 4 * 3.14159265358979323846;

        /** Reinitialization settings. */
        struct Reinit {
            /** The switch for step 4 of the escalation ladder: rebuilding the graph from agreeing candidates, also used for a kidnapped start. */
            bool isRewindAndReplayEnabled = true;
            /** Batches kept for rewind and replay. */
            double rewindBufferSeconds = 5.0;
            /** Candidates older than this are forgotten. */
            double candidateWindowSeconds = 1.0;
            /** Candidates agree when they are within these distances of each other, after moving them to the same time with odometry. */
            double agreementDistanceMeters = 0.10;
            double agreementAngleRadians = 2 * 3.14159265358979323846 / 180;
            /** A reinit needs this many agreeing candidates, or agreeing candidates from at least two cameras. */
            int minimumAgreeingCandidates = 3;
            /** A single-tag candidate is only trusted below this ambiguity. */
            double maximumSingleTagAmbiguity = 0.2;
            /**
             * A single-tag candidate is only trusted when its heading is this close to the graph's heading, which comes from the gyro.
             * This rejects the flipped one of a single tag's two possible solutions.
             */
            double singleTagHeadingToleranceRadians = 10 * 3.14159265358979323846 / 180;
            /**
             * When a candidate's own frame is in the same batch (the same camera and capture time), the candidate is only trusted if its
             * camera was at most this far from the frame's tags, on average: far tags give poor poses.
             */
            double maximumCandidateTagDistanceMeters = 5.0;
            /**
             * ...and if the frame's corners, projected from the candidate's pose on the floor, land at most this far from where the camera
             * saw them (RMS, in pixels). It only catches gross errors: a candidate a few centimeters off, seen from a meter away, is already
             * 20 to 30 pixels off, while a flipped or badly solved one is off by a hundred or more.
             */
            double maximumCandidateReprojectionErrorPixels = 50;
            /**
             * A reinit keeps the graph's (gyro) heading, unless the agreeing candidates disagree with it by more than this angle, far beyond
             * vision's heading error, and were captured over at least this long, so the disagreement is persistent. Then the reinit takes the
             * candidates' heading. The angle is above the single-tag tolerance, so only multi-tag candidates can correct the heading.
             */
            double headingCorrectionMinimumAngleRadians = 15 * 3.14159265358979323846 / 180;
            double headingCorrectionMinimumSpanSeconds = 0.5;
            /** The minimum time between two reinitializations. */
            double cooldownSeconds = 2.0;
            /** The standard deviations of the prior that a reinit puts on the candidate pose: x, y, z, roll, pitch, yaw. */
            double positionStandardDeviationMeters = 0.05;
            double headingStandardDeviationRadians = 0.05;
        } reinit;
    };
}
