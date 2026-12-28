/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <gtsam/nonlinear/FixedLagSmoother.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <deque>
#include <limits>
#include <optional>
#include <unordered_set>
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
     *   <li>Pose-chain mode (no persistent variables): skips building the full-window ordering-constraint map whenever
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

        /**
         * @param smootherLagSeconds how long a pose stays in the window after the newest timestamp, in seconds
         * @param parameters         iSAM2's parameters
         */
        OrderedFixedLagSmoother(double smootherLagSeconds, const gtsam::ISAM2Params &parameters);

        virtual ~OrderedFixedLagSmoother() = default;

        /**
         * Adds the factors and the values, and removes the poses that left the window. It is virtual, like {@link #marginalize}, only so
         * that a test can put a smoother that checks every update in the localizer's place.
         *
         * @param newFactors the factors to add
         * @param newTheta   the first values of the keys the graph does not have yet
         * @param timestamps the timestamp of every new key, in seconds, and of any pose whose time changed
         */
        virtual void update(const gtsam::NonlinearFactorGraph &newFactors,
                            const gtsam::Values &newTheta,
                            const KeyTimestampMap &timestamps);

        /**
         * @param reEliminatedExistingCount how many of the variables already in the Bayes tree an update re-eliminates
         * @param variableCount             how many variables the graph has once the update's new ones are added
         * @return whether iSAM2 then re-eliminates and reorders the whole graph, instead of only the affected part
         */
        static bool predictsBatch(size_t reEliminatedExistingCount, size_t variableCount);

        const gtsam::ISAM2 &getISAM2() const { return isam; }

        /** @return the result of the last update's iSAM2 update, the one that added the new factors */
        const gtsam::ISAM2Result &getISAM2Result() const { return isamResult; }

        const UpdateSummary &getUpdateSummary() const { return updateSummary; }

        const gtsam::NonlinearFactorGraph &getFactors() const { return isam.getFactorsUnsafe(); }

        const gtsam::Values &getLinearizationPoint() const { return isam.getLinearizationPoint(); }

        gtsam::Values calculateEstimate() const { return isam.calculateEstimate(); }

        template<typename T>
        T calculateEstimate(gtsam::Key key) const {
            return isam.calculateEstimate<T>(key);
        }

        gtsam::Matrix marginalCovariance(gtsam::Key key) const { return isam.marginalCovariance(key); }

        /** @return the timestamp of every key the smoother holds, in seconds */
        const KeyTimestampMap &getTimestamps() const { return keyTimestamps; }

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

        /** The group of each key in the ordering CCOLAMD gives iSAM2: a key is eliminated before every key of a higher group. */
        using OrderingGroups = gtsam::FastMap<gtsam::Key, int>;

        /** The poses an update takes out of the window. */
        struct ExpiredPoses {
            /** The poses in the graph, or in the update's new factors, which are marginalized out. */
            gtsam::KeyVector marginalizableKeys;
            /** The poses that have a value but are in no factor, which are removed as they are. */
            gtsam::KeyVector unconnectedKeys;
        };

        /**
         * Records the timestamps of new keys, which makes each a pose in the queue or a persistent key, and of poses whose time changed.
         */
        void addTimestamps(const KeyTimestampMap &timestamps);

        /**
         * @return whether a factor of the graph, or one of the update's new factors, uses the key
         */
        bool isInGraph(gtsam::Key key, const gtsam::KeySet &newFactorKeys) const;

        /**
         * @return the poses older than the lag, which it takes out of the queue
         */
        ExpiredPoses takeExpiredPoses(const gtsam::KeySet &newFactorKeys, const gtsam::Values &newTheta);

        /**
         * @return the keys iSAM2 must re-eliminate for the expiring poses that are in the tree to become leaves; empty when they already are
         */
        std::unordered_set<gtsam::Key> findKeysToReEliminate(const gtsam::KeyVector &marginalizableKeys) const;

        /**
         * @return the groups of a window of poses only: the expiring poses before every other key of the graph
         */
        OrderingGroups createPoseChainGroups(const gtsam::KeySet &newFactorKeys, const gtsam::KeyVector &marginalizableKeys) const;

        /**
         * @param reEliminatedKeys the keys iSAM2 is told to re-eliminate, which become every key when the whole graph is expected to be
         * @return the groups of a graph with persistent keys, for what the update is predicted to re-eliminate, or nothing for no groups
         */
        std::optional<OrderingGroups> createGroupsWithPersistentKeys(const gtsam::NonlinearFactorGraph &newFactors, const gtsam::Values &newTheta,
                                                                     const gtsam::KeySet &newFactorKeys,
                                                                     const gtsam::KeyVector &marginalizableKeys,
                                                                     gtsam::KeyList &reEliminatedKeys);

        OrderingGroups createBatchGroups(const gtsam::KeySet &newFactorKeys, const gtsam::KeyVector &marginalizableKeys) const;

        OrderingGroups createIncrementalGroups(const gtsam::KeySet &affectedKeys, const gtsam::KeySet &newFactorKeys,
                                               const gtsam::KeyVector &marginalizableKeys) const;

        /**
         * After the iSAM2 update: forgets the keys iSAM2 did not use, removes the expired poses that are in no factor, and marginalizes
         * the others out once they are leaves.
         */
        void removeExpiredPoses(ExpiredPoses &expiredPoses);

        void enqueuePose(double timestamp, gtsam::Key key);

        /**
         * @return whether iSAM2 can remove the keys from the Bayes tree as it is now without removing anything else
         */
        bool areLeaves(const gtsam::KeyVector &keys) const;

        /**
         * Re-eliminates what stands between the keys and the leaves, with the keys ordered before every other variable.
         */
        void moveToLeaves(const gtsam::KeyVector &keys);

        double smootherLagSeconds;
        /** The newest timestamp given so far, in seconds. */
        double currentTimestamp = -std::numeric_limits<double>::max();
        AccessibleISAM2 isam;
        gtsam::ISAM2Result isamResult;
        UpdateSummary updateSummary;
        KeyTimestampMap keyTimestamps;
        /** The poses in the window, oldest first. */
        std::deque<std::pair<double, gtsam::Key>> poseQueue;
        /** The keys that never expire, each once, in the order they were first given. */
        gtsam::KeyVector persistentKeys;
    };
}
