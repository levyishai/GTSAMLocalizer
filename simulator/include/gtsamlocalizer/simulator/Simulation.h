#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"
#include "gtsamlocalizer/LocalizerTypes.h"
#include "gtsamlocalizer/MapState.h"
#include "gtsamlocalizer/simulator/FieldLayout.h"
#include "gtsamlocalizer/simulator/SimulatedCamera.h"
#include "gtsamlocalizer/simulator/Trajectory.h"

#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace gtsamlocalizer::simulator {
    /**
     * Everything about one simulated run: the robot's path, its sensors and their noise, and the faults to inject.
     */
    struct ScenarioConfig {
        std::uint64_t seed = 1;
        double durationSeconds = 20;
        double loopPeriodSeconds = 0.02;
        double odometryRateHertz = 250;

        Trajectory::Config trajectory;
        std::vector<Trajectory::Shift> shifts;

        FieldLayout trueLayout;
        std::vector<SimulatedCamera::Config> cameras;

        /** The real odometry noise: a floor plus a fraction of each step's length, per axis, and a heading noise per step. */
        double odometryTranslationNoiseFloorMeters = 0.0002;
        double odometryTranslationNoiseFraction = 0.02;
        double odometryHeadingNoiseRadians = 0.0002;
        /**
         * Noise on the height, roll and pitch each odometry step reports, per step. Wheels cannot measure them, so this is what keeps the
         * pose on the floor: the localizer's flat-floor factor, not the odometry.
         */
        double odometryOffPlaneNoise = 0;
        /** A wheel radius error: the odometry reports this fraction more distance than the robot drove. */
        double odometryScaleError = 0;
        /**
         * The yaw change the wheels imply, which each step carries as a quality signal: the true yaw change with the wheel radius error, plus
         * a floor and a fraction of the yaw change as noise. The step's own rotation is the gyro's. The signals come from their own random
         * numbers, so they leave every other value of a run as it was.
         */
        double wheelYawNoiseFloorRadians = 0.0002;
        double wheelYawNoiseFraction = 0.02;
        /** The standard deviations reported to the localizer, as a multiple of the real noise. */
        double reportedOdometryNoiseMultiplier = 1.5;

        /**
         * An odometry whose real noise follows the step builder's noise formula (GTSAMOdometryStepBuilder's), with known values, from each
         * step's own quality signals, instead of the fixed noise above: for testing a fit of the formula. While the wheels slip, the
         * kinematic residual and the wheel-yaw mismatch grow, and the noise with them; while a collision is flagged, the noise is multiplied.
         * Off by default.
         */
        struct NoiseFormula {
            bool isEnabled = false;
            double translationFloorMetersPerSquareRootSecond = 0.003;
            double translationMetersPerSquareRootMeter = 0.02;
            double kinematicResidualSpeedGainSquareRootSeconds = 0.12;
            double yawMismatchSpeedGainMeterSquareRootSecondsPerRadian = 0.015;
            double rotationFloorRadiansPerSquareRootSecond = 0.0015;
            double rotationRadiansPerSquareRootRadian = 0.002;
            double collisionFactor = 10;
            /** Slips start at random at this rate, and each lasts a random time in this range. */
            double slipsPerSecond = 0.25;
            double minimumSlipSeconds = 0.3;
            double maximumSlipSeconds = 1.0;
            /** The kinematic residual of a step is the size of a normal number with this standard deviation per second of the step. */
            double kinematicResidualMetersPerSecond = 0.005;
            double slipKinematicResidualMetersPerSecond = 0.15;
            /** In a slip, the wheels' yaw change also gets a normal error with this standard deviation per second of the step. */
            double slipYawMismatchRadiansPerSecond = 0.3;
            /** Collisions start at random at this rate, each flagged for this long. */
            double collisionsPerSecond = 0;
            double collisionSeconds = 0.25;
        };
        NoiseFormula odometryNoiseFormula;

        /**
         * A bump the robot drives over: its front rises, then its back, while its center rises and comes down again. The robot's true pose
         * stays the one on the flat floor; its cameras move with the tilted robot.
         */
        struct Bump {
            double startTimeSeconds = 0;
            double durationSeconds = 1;
            double peakPitchRadians = 0;
            /** The roll goes with the pitch, as when the robot climbs the bump at an angle. */
            double peakRollRadians = 0;
            double peakHeightMeters = 0;
        };
        std::vector<Bump> bumps;
        /** A constant error of the roll and the pitch each odometry step carries, which otherwise are the true ones. */
        double gyroTiltErrorRadians = 0;
        /** Whether the odometry steps carry the gyro's roll and pitch at all. */
        bool isGyroTiltReported = true;

        struct Reset {
            double timeSeconds = 0;
            /** Applied to the true pose, to give the localizer a wrong reset pose. */
            gtsam::Pose3 error;
            PoseStandardDeviations standardDeviations{0.02, 0.02, 0.001, 0.001, 0.001, 0.02};
        };
        std::vector<Reset> resets = {Reset()};
        std::vector<double> reinitRequestTimesSeconds;
        /** Times at which the batch asks the localizer to freeze its map. */
        std::vector<double> freezeMapTimesSeconds;

        /** Time ranges, in seconds, in which no camera delivers frames. */
        std::vector<std::pair<double, double>> blackouts;
        double flippedFrameProbability = 0;
        double outlierCornerProbability = 0;
        double outlierCornerPixels = 40;

        bool shouldGenerateCandidates = true;
        double candidatePositionNoiseMeters = 0.03;
        double candidateHeadingNoiseRadians = 0.01;
        /** Every candidate comes from a single tag, as when no camera sees two tags at once. */
        bool areCandidatesSingleTag = false;
        /**
         * The chance that a single-tag candidate is the tag's other, wrong solution. An ambiguous view gives the same wrong solution frame
         * after frame, so the flipped candidates of one camera agree with each other, like the real ones do.
         */
        double flippedSingleTagCandidateProbability = 0;
        /** Extra candidates that are wrong, at these times, to check that one bad candidate does not trigger a reinit. */
        std::vector<std::pair<double, gtsam::Pose3>> wrongCandidates;
        /**
         * An error in every generated candidate, in the robot's frame, as from a solve that uses a wrong layout: the candidates then agree with
         * each other but not with their own frames' corners.
         */
        gtsam::Pose3 candidateError;

        /** Whether the result keeps every batch the localizer received, for writing a batch file. */
        bool shouldRecordBatches = false;
    };

    struct CycleRecord {
        double timeSeconds = 0;
        bool hasPose = false;
        gtsam::Pose3 truePose;
        gtsam::Pose3 estimatedPose;
        gtsam::Pose3 odometryOnlyPose;
        Health health = Health::LOST;
        double fieldXStandardDeviationMeters = 0;
        double fieldYStandardDeviationMeters = 0;
        bool isFaulted = false;
    };

    struct SimulationResult {
        std::vector<CycleRecord> records;
        std::vector<CycleResult> cycleResults;
        std::map<FrameDecision, int> frameDecisionCounts;
        std::vector<ReinitEvent> reinitEvents;
        int framesWithFlippedCorners = 0;
        int framesWithOutlierCorner = 0;
        /** The localizer's estimates when the run ended. */
        EstimationReport finalEstimationReport;
        /** The localizer's map when the run ended. */
        MapState finalMap;
        /** Every batch the localizer received, in order, when the scenario records them. */
        std::vector<CycleBatch> batches;

        /**
         * @return the root-mean-square position error, in meters, of the records with a pose from the given time on
         */
        double calculateRmsPositionErrorMeters(double fromTimeSeconds) const;

        double calculateMaximumPositionErrorMeters(double fromTimeSeconds) const;

        double calculateMaximumHeadingErrorRadians(double fromTimeSeconds) const;

        /**
         * @return the largest position error, in meters, of the odometry-only estimate from the given time on
         */
        double calculateMaximumOdometryOnlyErrorMeters(double fromTimeSeconds) const;
    };

    class Simulation {
    public:
        static constexpr const char *DEFAULT_LAYOUT_FILE_NAME = "2026-rebuilt-welded.csv";
        static constexpr const char *GENERIC_CAMERA_RIG_FILE_NAME = "generic-camera-rig.csv";
        /** An optional rig of your own cameras, in the data folder's local folder, which git ignores. Tests that use it skip without it. */
        static constexpr const char *LOCAL_CAMERA_RIG_FILE_NAME = "local/camera-rig.csv";

        /**
         * The data folder is the source folder the build was made from, unless the GTSAMLOCALIZER_SIMULATOR_DATA_DIRECTORY environment
         * variable names another one, for test programs that run on another machine than the one that built them.
         *
         * @return the path of a file in the simulator's data folder
         */
        static std::string getDataPath(const std::string &fileName);

        /**
         * @return a scenario on the 2026 field with the generic camera rig and the default noise
         */
        static ScenarioConfig createDefaultScenario();

        /**
         * @return the localizer config that matches the scenario's cameras and layout, as robot code would build it
         */
        static LocalizerConfig createLocalizerConfig(const ScenarioConfig &scenario);

        /**
         * @param scenario        the scenario
         * @param localizerConfig the localizer's config
         * @param map             a saved map for the localizer to start from, or nothing
         */
        static SimulationResult run(const ScenarioConfig &scenario, const LocalizerConfig &localizerConfig,
                                    const std::optional<MapState> &map = std::nullopt);
    };
}
