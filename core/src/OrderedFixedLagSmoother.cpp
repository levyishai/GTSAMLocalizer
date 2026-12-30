#include "gtsamlocalizer/OrderedFixedLagSmoother.h"

#include "gtsamlocalizer/TriangularElimination.h"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/BayesTreeMarginalizationHelper.h>

#include <algorithm>
#include <optional>
#include <unordered_set>
#include <vector>

namespace gtsamlocalizer {
    namespace {
        /** The share of the graph's variables from which iSAM2 re-eliminates all of them: kBatchThreshold in ISAM2::recalculate(). */
        constexpr double BATCH_SHARE = 0.65;

        using MarginalizationHelper = gtsam::BayesTreeMarginalizationHelper<gtsam::ISAM2>;

        bool isPose(gtsam::Key key) {
            return gtsam::Symbol(key).chr() == OrderedFixedLagSmoother::POSE_SYMBOL;
        }

        /**
         * @return the keys in the order of their values, so what iSAM2 gets does not depend on the set's own order
         */
        gtsam::KeyList toSortedList(const std::unordered_set<gtsam::Key> &keys) {
            std::vector<gtsam::Key> sortedKeys(keys.begin(), keys.end());
            std::sort(sortedKeys.begin(), sortedKeys.end());
            return gtsam::KeyList(sortedKeys.begin(), sortedKeys.end());
        }

        /**
         * @return the parameters with the library's dense elimination in place of GTSAM's QR elimination, which gives the same
         * results up to rounding and is faster while many quantities are estimated. A Cholesky factorization stays GTSAM's.
         */
        gtsam::ISAM2Params withTriangularElimination(gtsam::ISAM2Params parameters) {
            if (parameters.factorization == gtsam::ISAM2Params::QR)
                parameters.eliminationFunction = TriangularElimination::eliminate;
            return parameters;
        }
    }

    OrderedFixedLagSmoother::OrderedFixedLagSmoother(double smootherLagSeconds, const gtsam::ISAM2Params &parameters)
            : smootherLagSeconds(smootherLagSeconds), isam(withTriangularElimination(parameters)) {
    }

    bool OrderedFixedLagSmoother::predictsBatch(size_t reEliminatedExistingCount, size_t variableCount) {
        return static_cast<double>(reEliminatedExistingCount) >= static_cast<double>(variableCount) * BATCH_SHARE;
    }

    void OrderedFixedLagSmoother::update(const gtsam::NonlinearFactorGraph &newFactors,
                                         const gtsam::Values &newTheta,
                                         const KeyTimestampMap &timestamps) {
        updateSummary = UpdateSummary();
        addTimestamps(timestamps);

        const gtsam::KeySet newFactorKeys = newFactors.keys();
        ExpiredPoses expiredPoses = takeExpiredPoses(newFactorKeys, newTheta);

        const std::unordered_set<gtsam::Key> keysToReEliminate = findKeysToReEliminate(expiredPoses.marginalizableKeys);
        gtsam::KeyList reEliminatedKeys = toSortedList(keysToReEliminate);
        std::optional<OrderingGroups> orderingGroups;
        if (!persistentKeys.empty())
            orderingGroups = createGroupsWithPersistentKeys(newFactors, newTheta, newFactorKeys, expiredPoses.marginalizableKeys, reEliminatedKeys);
        else if (!keysToReEliminate.empty())
            // With poses only, the groups of the whole window are built only when an expiring pose is not a leaf yet.
            orderingGroups = createPoseChainGroups(newFactorKeys, expiredPoses.marginalizableKeys);

        isamResult = isam.update(newFactors, newTheta, gtsam::FactorIndices{}, orderingGroups, {}, reEliminatedKeys);
        removeExpiredPoses(expiredPoses);
    }

    bool OrderedFixedLagSmoother::isInGraph(gtsam::Key key, const gtsam::KeySet &newFactorKeys) const {
        const gtsam::VariableIndex &variableIndex = isam.getVariableIndex();
        return newFactorKeys.exists(key) || variableIndex.find(key) != variableIndex.end();
    }

    OrderedFixedLagSmoother::ExpiredPoses OrderedFixedLagSmoother::takeExpiredPoses(const gtsam::KeySet &newFactorKeys,
                                                                                    const gtsam::Values &newTheta) {
        ExpiredPoses expiredPoses;
        const double cutoffTimestamp = currentTimestamp - smootherLagSeconds;
        while (!poseQueue.empty() && poseQueue.front().first < cutoffTimestamp) {
            const gtsam::Key key = poseQueue.front().second;
            poseQueue.pop_front();
            const auto timestampEntry = keyTimestamps.find(key);
            if (timestampEntry == keyTimestamps.end())
                continue;
            if (isInGraph(key, newFactorKeys))
                expiredPoses.marginalizableKeys.push_back(key);
            else if (isam.valueExists(key) || newTheta.exists(key))
                expiredPoses.unconnectedKeys.push_back(key);
            else
                keyTimestamps.erase(timestampEntry);
        }
        return expiredPoses;
    }

    std::unordered_set<gtsam::Key> OrderedFixedLagSmoother::findKeysToReEliminate(const gtsam::KeyVector &marginalizableKeys) const {
        const gtsam::VariableIndex &variableIndex = isam.getVariableIndex();
        gtsam::KeyVector keysInTree;
        keysInTree.reserve(marginalizableKeys.size());
        for (const gtsam::Key key : marginalizableKeys)
            if (variableIndex.find(key) != variableIndex.end())
                keysInTree.push_back(key);
        if (keysInTree.empty())
            return {};
        return MarginalizationHelper::gatherAdditionalKeysToReEliminate(isam, keysInTree);
    }

    OrderedFixedLagSmoother::OrderingGroups OrderedFixedLagSmoother::createPoseChainGroups(const gtsam::KeySet &newFactorKeys,
                                                                                         const gtsam::KeyVector &marginalizableKeys) const {
        OrderingGroups groups;
        for (const auto &entry : keyTimestamps)
            if (isInGraph(entry.first, newFactorKeys))
                groups[entry.first] = 1;
        for (const gtsam::Key key : marginalizableKeys)
            groups[key] = 0;
        return groups;
    }

    /**
     * Every key the update re-eliminates needs its group, also one re-eliminated only because it is relinearized: a key without a group
     * is ordered with the expiring poses, where COLAMD may put it before one of them. iSAM2's look-ahead gives them all. It decides what
     * to relinearize from the solution's change, so that is brought up to date first, as the update itself does before it decides.
     */
    std::optional<OrderedFixedLagSmoother::OrderingGroups> OrderedFixedLagSmoother::createGroupsWithPersistentKeys(
            const gtsam::NonlinearFactorGraph &newFactors, const gtsam::Values &newTheta, const gtsam::KeySet &newFactorKeys,
            const gtsam::KeyVector &marginalizableKeys, gtsam::KeyList &reEliminatedKeys) {
        const auto &nodes = isam.nodes();
        isam.getDelta();
        gtsam::ISAM2UpdateParams lookAheadParameters;
        if (!reEliminatedKeys.empty())
            lookAheadParameters.extraReelimKeys = reEliminatedKeys;
        const gtsam::KeySet affectedKeys = isam.predictUpdateInfo(newFactors, newTheta, lookAheadParameters).first;
        size_t affectedExistingCount = 0;
        for (const gtsam::Key key : affectedKeys)
            if (nodes.find(key) != nodes.end())
                affectedExistingCount++;
        updateSummary.isBatchPredicted = predictsBatch(affectedExistingCount, isam.getLinearizationPoint().size() + newTheta.size());

        OrderingGroups groups;
        if (updateSummary.isBatchPredicted) {
            groups = createBatchGroups(newFactorKeys, marginalizableKeys);
            // The groups count on every variable being re-eliminated. Marking them all makes that hold whichever way iSAM2 decides,
            // so if its rule ever differs from predictsBatch(), the groups still fit what it orders. When the rule agrees, iSAM2
            // re-eliminates them all anyway, and the marks change nothing.
            reEliminatedKeys.clear();
            for (const auto &entry : isam.getVariableIndex())
                reEliminatedKeys.push_back(entry.first);
        } else {
            groups = createIncrementalGroups(affectedKeys, newFactorKeys, marginalizableKeys);
        }
        if (groups.empty())
            return std::nullopt;
        return groups;
    }

    /**
     * The whole graph is ordered: every pose in the order of its key, each in a group of its own, and the persistent keys last. CCOLAMD
     * takes group indices below the number of keys, so the last poses share the highest group that still leaves one for the
     * persistent keys.
     */
    OrderedFixedLagSmoother::OrderingGroups OrderedFixedLagSmoother::createBatchGroups(const gtsam::KeySet &newFactorKeys,
                                                                                     const gtsam::KeyVector &marginalizableKeys) const {
        std::vector<gtsam::Key> poseKeys;
        std::vector<gtsam::Key> graphPersistentKeys;
        poseKeys.reserve(marginalizableKeys.size() + poseQueue.size());
        for (const gtsam::Key key : marginalizableKeys)
            poseKeys.push_back(key);
        for (const auto &entry : poseQueue)
            if (isInGraph(entry.second, newFactorKeys))
                poseKeys.push_back(entry.second);
        for (const gtsam::Key key : persistentKeys)
            if (isInGraph(key, newFactorKeys))
                graphPersistentKeys.push_back(key);
        std::sort(poseKeys.begin(), poseKeys.end());
        poseKeys.erase(std::unique(poseKeys.begin(), poseKeys.end()), poseKeys.end());

        OrderingGroups groups;
        const size_t keyCount = poseKeys.size() + graphPersistentKeys.size();
        if (keyCount < 2)
            return groups;
        int persistentGroup = 0;
        for (size_t i = 0; i < poseKeys.size(); i++) {
            const int poseGroup = static_cast<int>(std::min(i, keyCount - 2));
            groups[poseKeys[i]] = poseGroup;
            persistentGroup = std::max(persistentGroup, poseGroup + 1);
        }
        persistentGroup = std::min(persistentGroup, static_cast<int>(keyCount - 1));
        for (const gtsam::Key key : graphPersistentKeys)
            groups[key] = persistentGroup;
        return groups;
    }

    /**
     * iSAM2 orders exactly the affected keys: the expiring poses first, then each other pose in a group of its own, then the persistent
     * keys. The groups 0 to n - 1 of n keys are in bounds, and they still are if iSAM2 re-eliminates the whole graph instead, since the
     * graph has at least as many variables.
     */
    OrderedFixedLagSmoother::OrderingGroups OrderedFixedLagSmoother::createIncrementalGroups(const gtsam::KeySet &affectedKeys,
                                                                                           const gtsam::KeySet &newFactorKeys,
                                                                                           const gtsam::KeyVector &marginalizableKeys) const {
        std::vector<gtsam::Key> expiringPoseKeys;
        std::vector<gtsam::Key> stayingPoseKeys;
        std::vector<gtsam::Key> affectedPersistentKeys;
        const std::unordered_set<gtsam::Key> marginalizableKeySet(marginalizableKeys.begin(), marginalizableKeys.end());
        for (const gtsam::Key key : affectedKeys) {
            if (!isInGraph(key, newFactorKeys))
                continue;
            if (!isPose(key))
                affectedPersistentKeys.push_back(key);
            else if (marginalizableKeySet.count(key) > 0)
                expiringPoseKeys.push_back(key);
            else
                stayingPoseKeys.push_back(key);
        }

        OrderingGroups groups;
        const size_t keyCount = expiringPoseKeys.size() + stayingPoseKeys.size() + affectedPersistentKeys.size();
        if (keyCount < 2)
            return groups;
        const int lastGroup = static_cast<int>(keyCount - 1);
        int nextGroup = 0;
        if (!expiringPoseKeys.empty()) {
            for (const gtsam::Key key : expiringPoseKeys)
                groups[key] = 0;
            nextGroup = 1;
        }
        for (const gtsam::Key key : stayingPoseKeys)
            groups[key] = std::min(nextGroup++, lastGroup);
        const int persistentGroup = std::min(nextGroup, lastGroup);
        for (const gtsam::Key key : affectedPersistentKeys)
            groups[key] = persistentGroup;
        return groups;
    }

    void OrderedFixedLagSmoother::removeExpiredPoses(ExpiredPoses &expiredPoses) {
        gtsam::KeyVector &marginalizableKeys = expiredPoses.marginalizableKeys;
        if (!isamResult.unusedKeys.empty()) {
            for (const gtsam::Key key : isamResult.unusedKeys) {
                keyTimestamps.erase(key);
                // A persistent key that is added again later is then listed once, not twice.
                if (!isPose(key))
                    persistentKeys.erase(std::remove(persistentKeys.begin(), persistentKeys.end(), key), persistentKeys.end());
            }
            marginalizableKeys.erase(std::remove_if(marginalizableKeys.begin(), marginalizableKeys.end(),
                                                    [&](gtsam::Key key) { return isamResult.unusedKeys.exists(key); }),
                                     marginalizableKeys.end());
        }
        if (!expiredPoses.unconnectedKeys.empty()) {
            isam.removeVariables(gtsam::KeySet(expiredPoses.unconnectedKeys.begin(), expiredPoses.unconnectedKeys.end()));
            for (const gtsam::Key key : expiredPoses.unconnectedKeys)
                keyTimestamps.erase(key);
        }
        if (marginalizableKeys.empty())
            return;

        // The groups put the expiring poses at the leaves only as far as the prediction held, and with poses only an update without
        // groups may have moved a pose that was a leaf. So the tree itself is asked.
        if (!areLeaves(marginalizableKeys)) {
            moveToLeaves(marginalizableKeys);
            updateSummary.hasMovedExpiringPosesToLeaves = true;
        }
        if (areLeaves(marginalizableKeys)) {
            marginalize(marginalizableKeys);
            for (const gtsam::Key key : marginalizableKeys)
                keyTimestamps.erase(key);
        } else {
            // They stay in the graph, and in the queue as the oldest, so the next update tries again.
            for (const gtsam::Key key : marginalizableKeys)
                enqueuePose(keyTimestamps.at(key), key);
            updateSummary.postponedPoseCount = marginalizableKeys.size();
        }
    }

    void OrderedFixedLagSmoother::marginalize(const gtsam::KeyVector &leafKeys) {
        isam.marginalizeLeaves(gtsam::FastList<gtsam::Key>(leafKeys.begin(), leafKeys.end()));
    }

    void OrderedFixedLagSmoother::addTimestamps(const KeyTimestampMap &timestamps) {
        for (const auto &[key, timestamp] : timestamps) {
            const auto knownEntry = keyTimestamps.find(key);
            if (knownEntry == keyTimestamps.end()) {
                keyTimestamps.emplace(key, timestamp);
                if (isPose(key))
                    enqueuePose(timestamp, key);
                else
                    persistentKeys.push_back(key);
            } else if (knownEntry->second != timestamp) {
                // A pose given another time moves to that time's place in the queue, so it expires by its new time.
                if (isPose(key)) {
                    const auto queueEntry = std::find(poseQueue.begin(), poseQueue.end(), std::make_pair(knownEntry->second, key));
                    if (queueEntry != poseQueue.end())
                        poseQueue.erase(queueEntry);
                    enqueuePose(timestamp, key);
                }
                knownEntry->second = timestamp;
            }
            if (timestamp > currentTimestamp)
                currentTimestamp = timestamp;
        }
    }

    void OrderedFixedLagSmoother::enqueuePose(double timestamp, gtsam::Key key) {
        const std::pair<double, gtsam::Key> entry(timestamp, key);
        poseQueue.insert(std::upper_bound(poseQueue.begin(), poseQueue.end(), entry), entry);
    }

    bool OrderedFixedLagSmoother::areLeaves(const gtsam::KeyVector &keys) const {
        return MarginalizationHelper::gatherAdditionalKeysToReEliminate(isam, keys).empty();
    }

    void OrderedFixedLagSmoother::moveToLeaves(const gtsam::KeyVector &keys) {
        // The constraints of gtsam::IncrementalFixedLagSmoother: every variable in one group after the keys' own. They hold for
        // whatever part of the graph iSAM2 re-eliminates, since it drops the keys it does not order.
        OrderingGroups groups;
        for (const auto &entry : isam.getVariableIndex())
            groups[entry.first] = 1;
        for (const gtsam::Key key : keys)
            groups[key] = 0;
        const gtsam::KeyList reEliminatedKeys = toSortedList(MarginalizationHelper::gatherAdditionalKeysToReEliminate(isam, keys));
        isam.update(gtsam::NonlinearFactorGraph(), gtsam::Values(), gtsam::FactorIndices{}, groups, {}, reEliminatedKeys);
    }
}
