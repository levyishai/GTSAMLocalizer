#pragma once

#include "gtsamlocalizer/CameraModel.h"
#include "gtsamlocalizer/LocalizerTypes.h"

#include <gtsam/geometry/Pose3.h>

#include <algorithm>
#include <map>
#include <vector>

namespace gtsamlocalizer {
    /**
     * Whether a quantity is a known constant, or a variable the solver estimates with a prior around its configured value.
     * Every quantity defaults to FIXED, so turning one switch on never changes anything else.
     */
    enum class EstimationMode {
        FIXED = 0,
        ESTIMATED = 1
    };

    /** A tag of the layout: its pose on the field, and its size, the edge of its black square (6.5 inches for FRC tags). */
    struct TagConfig {
        gtsam::Pose3 fieldToTag;
        double sizeMeters = 6.5 * 0.0254;
    };

    /**
     * What pins the whole tag map when tags are estimated. The data only measures tags relative to each other and to the robot, so the map's
     * overall x, y and heading need something else.
     */
    enum class TagGauge {
        /**
         * Every tag has a prior at its layout pose, so the map is pinned by the average of all tags, and one badly placed tag barely moves it.
         */
        AVERAGE = 0,
        /**
         * One tag, the reference, is held at its layout pose. A small heading error in that one tag turns the whole map (0.5 degrees is
         * about 7 cm at 8 m), so this is for a reference tag whose pose was measured.
         */
        REFERENCE_TAG = 1
    };

    /** Which parts of the reference tag are held. */
    enum class ReferenceTagHold {
        /** Its whole pose: it is a constant. The default, and what createLearn uses. */
        FULL_POSE = 0,
        /** Only its x, y and yaw. Its height, roll and pitch are learned like every other tag's. What createLearnFull uses. */
        PLANAR_POSE = 1
    };

    /**
     * How the tag poses are handled. FIXED, the default, uses the layout as it is. ESTIMATED learns the tags live, each with a prior at its
     * layout pose: createLearn and createLearnFull are presets for a field whose layout is nearly right and for a field whose layout is not
     * known well. To drive on learned tags, make the config from the learned layout and keep them FIXED.
     */
    struct TagEstimationConfig {
        EstimationMode mode = EstimationMode::FIXED;
        TagGauge gauge = TagGauge::AVERAGE;
        int referenceTagID = 8;
        ReferenceTagHold referenceTagHold = ReferenceTagHold::FULL_POSE;
        /** The prior every estimated tag gets at its layout pose, on each translation and each rotation axis. */
        double priorPositionStandardDeviationMeters = 0.02;
        double priorAngleStandardDeviationRadians = 1.5 * 3.14159265358979323846 / 180;
        /** How tightly the reference tag's held parts are held, in meters and radians. */
        double referenceTagHoldStandardDeviation = 1e-4;

        /**
         * @return the preset for learning a field whose layout is close to right: priors of 2 cm and 1.5 degrees
         */
        static TagEstimationConfig createLearn() {
            TagEstimationConfig config;
            config.mode = EstimationMode::ESTIMATED;
            return config;
        }

        /**
         * @return the preset for learning a new field: priors of 10 cm and 5 degrees, so a badly placed tag can move, and a reference tag
         * (if used) that holds only its x, y and yaw. It needs calibrated, FIXED camera mounts and intrinsics.
         */
        static TagEstimationConfig createLearnFull() {
            TagEstimationConfig config = createLearn();
            config.referenceTagHold = ReferenceTagHold::PLANAR_POSE;
            config.priorPositionStandardDeviationMeters = 0.10;
            config.priorAngleStandardDeviationRadians = 5 * 3.14159265358979323846 / 180;
            return config;
        }
    };

    /**
     * @return the default prior standard deviations of estimated intrinsics: 5 pixels on the focal lengths and principal point, 0.01 on the
     * radial coefficients and 0.001 on the tangential ones. Set them from how good the camera's calibration is.
     */
    inline CameraModel::Intrinsics createDefaultIntrinsicsPriorStandardDeviations() {
        CameraModel::Intrinsics standardDeviations;
        standardDeviations << 5, 5, 5, 5, 0.01, 0.01, 0.001, 0.001, 0.01, 0.01, 0.01, 0.01;
        return standardDeviations;
    }

    /** One camera: where it is mounted, its calibration, and which of these the localizer may estimate. */
    struct CameraConfig {
        /**
         * The camera's pose relative to the robot, in WPILib's camera frame (x forward, y left, z up), like the transforms in robot code.
         */
        gtsam::Pose3 robotToCamera;
        /** The calibration, as CameraModel::Intrinsics describes it; CameraModel::createIntrinsics converts PhotonVision's form. */
        CameraModel::Intrinsics intrinsics = CameraModel::Intrinsics::Zero();
        /** The noise of the detected corners, in pixels. */
        double pixelStandardDeviation = 1.5;
        /** How much later than its reported capture time the camera really captures a frame. */
        double timeOffsetSeconds = 0;
        /**
         * How far a frame's real capture time may be from the one it reports, frame to frame (after the time offset): timestamp jitter,
         * the exposure, a rolling shutter's readout. A timing error moves every corner of the frame by its image velocity times the error,
         * which grows with the camera's speed and turn rate, so the localizer counts it as noise shared by the frame's corners. Zero
         * trusts the timestamps exactly; a timing noise set where there is none costs the frames information on every fast turn.
         */
        double captureTimeStandardDeviationSeconds = 0.01;
        /**
         * How far a whole tag may be shifted in this camera's picture, all four corners alike, as a standard deviation in pixels along each
         * axis: a tag a little off its place, a camera pointed a little off, a robot that leans. Unlike the corners' own noise it does not
         * average out over the corners. Zero for none.
         */
        double tagShiftStandardDeviationPixels = 15;

        EstimationMode mountMode = EstimationMode::FIXED;
        EstimationMode intrinsicsMode = EstimationMode::FIXED;
        EstimationMode timeOffsetMode = EstimationMode::FIXED;
        /** The priors of the estimated quantities, around the values above. The mount's are in its own frame. */
        PoseStandardDeviations mountPriorStandardDeviations{0.01, 0.01, 0.01, 3.14159265358979323846 / 180, 3.14159265358979323846 / 180,
                                                            3.14159265358979323846 / 180};
        CameraModel::Intrinsics intrinsicsPriorStandardDeviations = createDefaultIntrinsicsPriorStandardDeviations();
        double timeOffsetPriorStandardDeviationSeconds = 0.005;
    };

    /** A swerve module's location relative to the robot's center, in meters: x forward and y to the left. */
    struct SwerveModuleLocation {
        double xMeters = 0;
        double yMeters = 0;
    };

    /**
     * Every setting of the localizer. The defaults are starting points for a typical FRC robot; tune them from logs of yours. Times are in
     * seconds on the clock the inputs use.
     */
    struct LocalizerConfig {
        std::map<int, TagConfig> tags;
        TagEstimationConfig tagEstimation;
        /**
         * The odometry scale corrects a wheel radius error: the robot really moved this many times the distance odometry reports.
         * Estimated, it starts at this value with the prior standard deviation.
         */
        double odometryScale = 1.0;
        EstimationMode odometryScaleMode = EstimationMode::FIXED;
        double odometryScalePriorStandardDeviation = 0.01;

        std::map<int, CameraConfig> cameras;

        /**
         * The swerve modules' locations, in the order of every odometry step's module readings, or none when unknown. The localizer does
         * not use them: a batch file carries them once, in its config, for the offline tools that calibrate the modules from the readings.
         */
        std::vector<SwerveModuleLocation> swerveModuleLocations;

        /** The field's size, from the tag layout. The defaults are the 2026 field. */
        double fieldLengthMeters = 16.541;
        double fieldWidthMeters = 8.069;

        /** Robot poses are created on a fixed time grid at this rate. */
        double poseKeyRateHertz = 50;
        /** How far back in time the smoother keeps robot poses. Older frames are rejected. */
        double smootherLagSeconds = 2.0;
        /** The smoother relinearizes after this many updates. */
        int relinearizeSkip = 1;
        /** The pose covariance is recalculated at most this often, in robot time, because it costs solver time. */
        double covarianceIntervalSeconds = 0.1;
        /**
         * When any quantity is estimated, the results carry an estimation report at most this often, in robot time. The frame gate's
         * covariances of the estimated quantities, which change slowly, are recalculated at the same rate.
         */
        double estimationReportIntervalSeconds = 1.0;
        /**
         * When any quantity is estimated, the smoother is updated at most this often, in robot time. Estimated tags tie the whole graph
         * together, so an update costs many times more than with fixed tags. Between updates the pose follows odometry, and new frames
         * wait for the next update.
         */
        double estimationUpdateIntervalSeconds = 0.1;

        /** Pixel error, in standard deviations, after which the robust loss stops growing quadratically. */
        double huberThreshold = 1.345;
        /** A frame is rejected when its chi-square value is above this quantile of its chi-square distribution. */
        double frameGateProbability = 0.999;
        /** A frame captured more than this long after the newest odometry waits for odometry. Later than that, it is rejected. */
        double maximumFrameWaitSeconds = 0.1;

        /** The flat floor: tight standard deviations on the robot's height, roll and pitch. */
        double planarHeightStandardDeviationMeters = 0.001;
        double planarTiltStandardDeviationRadians = 0.001;

        /**
         * For a robot that leans, as on ramps and bumps: the cameras tilt with the robot, by the roll and pitch the gyro read (OdometryStep::gyroRollRadians
         * and gyroPitchRadians). The robot's pose stays the one on the flat floor. It is held there less tightly than without, by these
         * standard deviations instead of the two above: the tags show how high the robot stands, and what the gyro's tilt is wrong by.
         */
        struct GyroTilt {
            bool isEnabled = true;
            double heightStandardDeviationMeters = 0.1;
            double tiltStandardDeviationRadians = 2 * 3.14159265358979323846 / 180;
            /**
             * Whether the cameras tilt with the gyro also while tags or camera mounts are estimated, for the offline calibrations. Messages
             * and batch files do not carry it.
             */
            bool isUsedWhileEstimating = false;
        };
        GyroTilt gyroTilt;

        /**
         * @return whether the cameras tilt with the gyro. While tags or camera mounts are estimated they do not, unless an offline
         * calibration asks for it: the floor is what keeps those level, so the robot is then held to it strictly
         */
        bool usesGyroTilt() const {
            return gyroTilt.isEnabled && (gyroTilt.isUsedWhileEstimating || !isLevelEstimated());
        }

        /** @return whether tags or camera mounts are estimated, which the floor keeps level */
        bool isLevelEstimated() const {
            return tagEstimation.mode == EstimationMode::ESTIMATED ||
                   std::any_of(cameras.begin(), cameras.end(), [](const auto &camera) {
                       return camera.second.mountMode == EstimationMode::ESTIMATED;
                   });
        }

        /** @return how much a pose's height may vary, with the gyro's tilt used or not */
        double getFloorHeightStandardDeviationMeters() const {
            return usesGyroTilt() ? gyroTilt.heightStandardDeviationMeters : planarHeightStandardDeviationMeters;
        }

        /** @return how much a pose's roll and pitch may vary, with the gyro's tilt used or not */
        double getFloorTiltStandardDeviationRadians() const {
            return usesGyroTilt() ? gyroTilt.tiltStandardDeviationRadians : planarTiltStandardDeviationRadians;
        }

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
            /**
             * Whether the localizer may rebuild its graph from agreeing pose candidates (rewind and replay), which is also how it starts
             * when it was never given a pose.
             */
            bool isEnabled = true;
            /** Batches kept for rewind and replay. */
            double rewindBufferSeconds = 5.0;
            /** Candidates older than this are forgotten. */
            double candidateWindowSeconds = 1.0;
            /** Candidates agree when they are within these distances of each other, after moving them to the same time with odometry. */
            double agreementDistanceMeters = 0.15;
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
            double maximumCandidateTagDistanceMeters = 8.0;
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
            double cooldownSeconds = 0.2;
            /**
             * A localizer that has a pose may also reinitialize before it is LOST, once no frame was accepted for this long while the
             * cameras kept seeing tags where the pose does not expect them, as after a push the odometry did not see, or wheels that turned
             * without moving the robot. One tag is enough, since that is often all a camera sees, so a tag that was moved by more than the
             * gate allows takes the pose with it while it is the only one in sight. A value of lostAfterSeconds or more turns it off.
             */
            double contradictionSeconds = 0.2;
            /** The standard deviations of the prior that a reinit puts on the candidate pose: x, y, z, roll, pitch, yaw. */
            double positionStandardDeviationMeters = 0.05;
            double headingStandardDeviationRadians = 0.05;
        } reinit;
    };
}
