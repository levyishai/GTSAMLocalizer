#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"
#include "gtsamlocalizer/LocalizerTypes.h"
#include "gtsamlocalizer/MapState.h"
#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <map>
#include <optional>

namespace gtsamlocalizer {
    /**
     * The quantities that live as long as the localizer, unlike robot poses: tag poses, camera mounts, intrinsics and time offsets, and the
     * odometry scale. Each is a constant (FIXED) or a variable with a prior (ESTIMATE).
     * <p>
     * Variables stay in the smoother for good, because their timestamps are refreshed on every update, so the fixed-lag smoother never
     * marginalizes them. When the graph is rebuilt (after a reset, a reinit or a clock change), what was learned carries over as one joint
     * prior: the marginal of all the variables together. Separate priors per variable would lose what is known about the tags relative to
     * each other, which is far more than what is known about each one alone.
     */
    class EstimatedQuantities {
    public:
        /** The prior the variables start from: their values, and factors on them alone. */
        struct Prior {
            gtsam::Values values;
            gtsam::NonlinearFactorGraph factors;
        };

        struct TagStatisticsAccumulator {
            TagObservationStatistics statistics;
            double squaredPixelErrorSum = 0;
            int pixelValueCount = 0;
        };

        /** Everything a rebuilt graph takes over. */
        struct CarryOver {
            Prior prior;
            /** The values the quantities started from, for the report. */
            gtsam::Values startValues;
            std::map<int, TagStatisticsAccumulator> tagStatistics;
            /** When the first accepted frame of the learning arrived. */
            std::optional<double> dataStartTimeSeconds;
        };

        /**
         * Starts from the config: each estimated quantity at its configured value, with its configured prior.
         */
        explicit EstimatedQuantities(const LocalizerConfig &config);

        /**
         * Starts from a loaded map. The config must already have the map's values (see applyMap). Quantities the map estimated get the
         * map's joint covariance as their prior, so learning goes on from where it stopped; the others get their configured priors.
         */
        EstimatedQuantities(const LocalizerConfig &config, const MapState &map);

        /**
         * Starts from what an earlier graph learned.
         */
        EstimatedQuantities(const LocalizerConfig &config, CarryOver carryOver);

        /**
         * Starts again from what the graph learned, before a new smoother replaces the old one. The observation statistics and the start
         * values stay.
         */
        void startFrom(CarryOver carryOver);

        bool hasVariables() const;

        /** @return the keys of every variable, in a fixed order: tags by ID, then each camera's mount, intrinsics and time offset, then the scale */
        const gtsam::KeyVector &getKeys() const;

        /**
         * Adds every variable, with its prior, to a new smoother's first update.
         */
        void addTo(gtsam::NonlinearFactorGraph &factors, gtsam::Values &values, gtsam::FixedLagSmoother::KeyTimestampMap &timestamps,
                   double timeSeconds) const;

        /**
         * Keeps every variable inside the smoother's window.
         */
        void refreshTimestamps(gtsam::FixedLagSmoother::KeyTimestampMap &timestamps, double timeSeconds) const;

        /**
         * Reads the variables' estimates after a smoother update.
         */
        void readEstimates(const gtsam::IncrementalFixedLagSmoother &smoother);

        void readEstimates(const gtsam::ISAM2 &isam);

        gtsam::Pose3 getTagPose(int tagID) const;

        gtsam::Pose3 getMount(int cameraID) const;

        CameraModel::Intrinsics getIntrinsics(int cameraID) const;

        double getTimeOffsetSeconds(int cameraID) const;

        double getOdometryScale() const;

        FactorSlot<gtsam::Pose3> getTagSlot(int tagID) const;

        FactorSlot<gtsam::Pose3> getMountSlot(int cameraID) const;

        FactorSlot<CameraModel::Intrinsics> getIntrinsicsSlot(int cameraID) const;

        FactorSlot<double> getTimeOffsetSlot(int cameraID) const;

        std::optional<gtsam::Key> getOdometryScaleKey() const;

        /**
         * @return a variable's covariance, for the frame gate and the report: its marginal from the last {@link updateCovariances}, or its
         * prior's before that
         */
        const gtsam::Matrix &getCovariance(gtsam::Key key) const;

        /**
         * Recalculates every variable's covariance from the smoother, all at once from their joint marginal, which costs far less than
         * one marginal per variable. The caller does it once per report interval, since the estimated quantities change slowly.
         */
        void updateCovariances(const gtsam::IncrementalFixedLagSmoother &smoother);

        void updateCovariances(const gtsam::ISAM2 &isam);

        void recordTagObservation(int tagID, double timeSeconds, double distanceMeters, double viewAngleRadians, double squaredPixelErrorSum,
                                  int pixelValueCount);

        /**
         * @param smoother the smoother, or null before there is one
         * @return what a rebuilt graph starts from: the joint marginal of all the variables in the smoother at their current estimates
         */
        CarryOver createCarryOver(const gtsam::IncrementalFixedLagSmoother *smoother) const;

        CarryOver createCarryOver(const gtsam::ISAM2 &isam) const;

        /**
         * @param smoother    the smoother, or null before there is one
         * @param timeSeconds the robot time now, the end of the map's time span
         * @return every quantity's current value, with the joint covariance of the estimated ones
         */
        MapState createMapState(const gtsam::IncrementalFixedLagSmoother *smoother, double timeSeconds) const;

        MapState createMapState(const gtsam::ISAM2 &isam, double timeSeconds) const;

        /**
         * @param solution    the variables' values from a solve apart from the smoother, which must hold every variable
         * @param marginal    the variables' joint marginal covariance from that solve
         * @param timeSeconds the robot time now, the end of the map's time span
         * @return every quantity's value from the solve, with the joint covariance of the estimated ones
         */
        MapState createMapState(const gtsam::Values &solution, const gtsam::JointMarginal &marginal, double timeSeconds) const;

        /**
         * @return the current estimates, with the covariances from the last {@link updateCovariances}
         */
        EstimationReport createReport(double timeSeconds) const;

    private:
        void addVariableKeys();

        /**
         * @return each estimated quantity at its configured value with its configured prior. Also records the prior standard deviations.
         */
        Prior createConfigPrior();

        void addConfigPrior(gtsam::Key key, Prior &configPrior);

        /**
         * @return whether the smoother has the variables, which it has after its first update
         */
        CarryOver createCarryOverInternal(const gtsam::ISAM2 *isam) const;

        MapState createMapStateInternal(const gtsam::ISAM2 *isam, double timeSeconds) const;

        bool isInSmoother(const gtsam::ISAM2 *isam) const;

        /**
         * @return the joint covariance of all the variables, in the order of their keys, each in its own tangent space
         */
        gtsam::Matrix calculateJointCovariance(const gtsam::ISAM2 &isam) const;

        /**
         * @return the joint marginal as one matrix, in the order of the keys, each in its own tangent space
         */
        gtsam::Matrix assembleJointCovariance(const gtsam::JointMarginal &marginal) const;

        /**
         * @return a Gaussian prior on the keys together, from their joint covariance, held at the given values
         */
        static gtsam::NonlinearFactor::shared_ptr createJointPrior(const gtsam::KeyVector &priorKeys, const gtsam::Values &values,
                                                                   const gtsam::Matrix &covariance);

        /**
         * Calculates each variable's covariance under the current prior alone, for the gate before the smoother has the variable.
         */
        void calculatePriorCovariances();

        bool isTagVariable(int tagID) const;

        QuantityEstimate createQuantityEstimate(gtsam::Key key, const gtsam::Matrix &covariance) const;

        const LocalizerConfig config;
        gtsam::KeyVector keys;
        Prior prior;
        gtsam::Values startValues;
        gtsam::Values estimates;
        std::map<gtsam::Key, gtsam::Matrix> priorCovariances;
        gtsam::Matrix priorJointCovariance;
        std::optional<double> dataStartTimeSeconds;
        std::map<gtsam::Key, gtsam::Vector> configPriorStandardDeviations;
        std::map<gtsam::Key, gtsam::Matrix> smootherCovariances;
        std::map<int, TagStatisticsAccumulator> tagStatistics;
    };
}
