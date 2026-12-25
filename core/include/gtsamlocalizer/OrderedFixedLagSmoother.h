#pragma once

#include <gtsam/nonlinear/FixedLagSmoother.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <deque>
#include <limits>
#include <utility>

namespace gtsamlocalizer {
    /**
     * A deterministic, QR-based fixed-lag smoother wrapping gtsam::ISAM2 directly with chronological pose ordering and
     * persistent-variable-last elimination constraints.
     * <p>
     * Unlike gtsam::IncrementalFixedLagSmoother (which puts all non-marginalizable poses and persistent variables into a
     * single COLAMD group, allowing COLAMD to place older poses near the root and triggering expensive full batch reorders
     * on marginalization), this smoother maintains:
     * <ul>
     *   <li>Pure pose-chain mode (no persistent variables): skips building the full-window ordering-constraint map whenever
     *       expiring poses are already leaves in the Bayes tree.</li>
     *   <li>Persistent-variable mode (tags, mounts, intrinsics, time offsets, odometry scale): eliminates affected poses in
     *       strict chronological order below persistent variables, keeping expiring poses as pure leaves so marginalization
     *       rarely requires re-elimination or batch reorders.</li>
     * </ul>
     */
    class OrderedFixedLagSmoother {
    public:
        using KeyTimestampMap = gtsam::FixedLagSmoother::KeyTimestampMap;

        OrderedFixedLagSmoother(double smootherLag, const gtsam::ISAM2Params &parameters);

        void update(const gtsam::NonlinearFactorGraph &newFactors,
                    const gtsam::Values &newTheta,
                    const KeyTimestampMap &timestamps);

        const gtsam::ISAM2 &getISAM2() const { return isam_; }

        const gtsam::ISAM2Result &getISAM2Result() const { return isamResult_; }

        const gtsam::NonlinearFactorGraph &getFactors() const { return isam_.getFactorsUnsafe(); }

        const gtsam::Values &getLinearizationPoint() const { return isam_.getLinearizationPoint(); }

        gtsam::Values calculateEstimate() const { return isam_.calculateEstimate(); }

        template<typename T>
        T calculateEstimate(gtsam::Key key) const {
            return isam_.calculateEstimate<T>(key);
        }

        gtsam::Matrix marginalCovariance(gtsam::Key key) const { return isam_.marginalCovariance(key); }

        const KeyTimestampMap &timestamps() const { return keyTimestamps_; }

    private:
        struct AccessibleISAM2 : public gtsam::ISAM2 {
            using gtsam::ISAM2::ISAM2;
            using gtsam::ISAM2::removeVariables;
        };

        double smootherLag_;
        double currentTimestamp_ = -std::numeric_limits<double>::max();
        size_t updateCount_ = 0;
        AccessibleISAM2 isam_;
        gtsam::ISAM2Result isamResult_;
        KeyTimestampMap keyTimestamps_;
        std::deque<std::pair<double, gtsam::Key>> poseQueue_;
        gtsam::KeyVector persistentKeys_;
    };
}
