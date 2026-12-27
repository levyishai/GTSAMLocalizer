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
     * <p>
     * A key's symbol decides whether it expires. A key with the character {@link POSE_SYMBOL} is a pose: it leaves the window once its
     * timestamp is older than the lag. The poses are ordered by their keys, so their indices should grow with their times, as the
     * localizer's do; an order that is not the order in time costs solver time. Every other key is persistent: it never expires,
     * whatever its timestamp, and needs no timestamp after its first.
     * <p>
     * The ordering constraints come from a prediction of what the iSAM2 update will re-eliminate: iSAM2's own look-ahead, and
     * {@link predictsBatch}, a copy of the rule by which iSAM2 chooses between re-eliminating a part of the graph and all of it, which
     * must follow iSAM2's. The look-ahead reads iSAM2's solution as it is, so the smoother brings the solution up to date first, which a
     * caller that reads an estimate after every update, as the localizer does, has already done. A wrong prediction costs solver time
     * and never the result: the expiring poses are checked after the update, and when they are not leaves a second update puts them
     * there before they are removed. A pose that is not a leaf is never removed.
     */
    class OrderedFixedLagSmoother {
    public:
        using KeyTimestampMap = gtsam::FixedLagSmoother::KeyTimestampMap;

        /** The symbol character of the keys that expire. */
        static constexpr unsigned char POSE_SYMBOL = 'x';

        /**
         * What the last update did besides the iSAM2 update that added the new factors.
         */
        struct UpdateSummary {
            /**
             * Whether the smoother expected iSAM2 to re-eliminate the whole graph, and so ordered all of it. Without persistent
             * variables the smoother predicts nothing, and this stays false.
             */
            bool isBatchPredicted = false;
            /** Whether the expiring poses were not leaves after the update, so a second update put them there. */
            bool hasMovedExpiringPosesToLeaves = false;
            /** How many expired poses stay in the graph because they are still not leaves. The next update tries again. */
            size_t postponedPoseCount = 0;
        };

        OrderedFixedLagSmoother(double smootherLag, const gtsam::ISAM2Params &parameters);

        virtual ~OrderedFixedLagSmoother() = default;

        virtual void update(const gtsam::NonlinearFactorGraph &newFactors,
                            const gtsam::Values &newTheta,
                            const KeyTimestampMap &timestamps);

        /**
         * @param reEliminatedExistingCount how many of the variables already in the Bayes tree an update re-eliminates
         * @param variableCount             how many variables the graph has once the update's new ones are added
         * @return whether iSAM2 then re-eliminates and reorders the whole graph, instead of only the affected part
         */
        static bool predictsBatch(size_t reEliminatedExistingCount, size_t variableCount);

        const gtsam::ISAM2 &getISAM2() const { return isam_; }

        /** @return the result of the last update's iSAM2 update, the one that added the new factors */
        const gtsam::ISAM2Result &getISAM2Result() const { return isamResult_; }

        const UpdateSummary &getUpdateSummary() const { return updateSummary_; }

        const gtsam::NonlinearFactorGraph &getFactors() const { return isam_.getFactorsUnsafe(); }

        const gtsam::Values &getLinearizationPoint() const { return isam_.getLinearizationPoint(); }

        gtsam::Values calculateEstimate() const { return isam_.calculateEstimate(); }

        template<typename T>
        T calculateEstimate(gtsam::Key key) const {
            return isam_.calculateEstimate<T>(key);
        }

        gtsam::Matrix marginalCovariance(gtsam::Key key) const { return isam_.marginalCovariance(key); }

        const KeyTimestampMap &timestamps() const { return keyTimestamps_; }

    protected:
        /**
         * Removes expired poses from the graph, leaving what they knew on the variables that stay. The update calls it only with poses
         * that are leaves of the Bayes tree: below a pose that is not, iSAM2 removes the whole subtree, which a release build does not check.
         */
        virtual void marginalize(const gtsam::KeyVector &leafKeys);

    private:
        struct AccessibleISAM2 : public gtsam::ISAM2 {
            using gtsam::ISAM2::ISAM2;
            using gtsam::ISAM2::removeVariables;
        };

        void addTimestamps(const KeyTimestampMap &timestamps);

        void enqueuePose(double timestamp, gtsam::Key key);

        /**
         * @return whether iSAM2 can remove the keys from the Bayes tree as it is now without removing anything else
         */
        bool areLeaves(const gtsam::KeyVector &keys) const;

        /**
         * Re-eliminates what stands between the keys and the leaves, with the keys ordered before every other variable.
         */
        void moveToLeaves(const gtsam::KeyVector &keys);

        double smootherLag_;
        double currentTimestamp_ = -std::numeric_limits<double>::max();
        AccessibleISAM2 isam_;
        gtsam::ISAM2Result isamResult_;
        UpdateSummary updateSummary_;
        KeyTimestampMap keyTimestamps_;
        /** The poses in the window, oldest first. */
        std::deque<std::pair<double, gtsam::Key>> poseQueue_;
        gtsam::KeyVector persistentKeys_;
    };
}
