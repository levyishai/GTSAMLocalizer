#include "gtsamlocalizer/OrderedFixedLagSmoother.h"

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
    }

    OrderedFixedLagSmoother::OrderedFixedLagSmoother(double smootherLag, const gtsam::ISAM2Params &parameters)
            : smootherLag_(smootherLag), isam_(parameters) {
    }

    bool OrderedFixedLagSmoother::predictsBatch(size_t reEliminatedExistingCount, size_t variableCount) {
        return static_cast<double>(reEliminatedExistingCount) >= static_cast<double>(variableCount) * BATCH_SHARE;
    }

    void OrderedFixedLagSmoother::update(const gtsam::NonlinearFactorGraph &newFactors,
                                         const gtsam::Values &newTheta,
                                         const KeyTimestampMap &timestamps) {
        updateSummary_ = UpdateSummary();

        // 1. Update timestamp registry and classify new pose vs persistent keys.
        addTimestamps(timestamps);

        // 2. Identify marginalizable pose keys strictly older than currentTimestamp_ - smootherLag_.
        const double cutoff = currentTimestamp_ - smootherLag_;
        gtsam::KeyVector marginalizableKeys;
        gtsam::KeyVector expiredPendingKeys;
        const gtsam::VariableIndex &varIndex = isam_.getVariableIndex();
        const gtsam::KeySet newFactorKeys = newFactors.keys();
        const auto isActive = [&](gtsam::Key k) {
            return newFactorKeys.exists(k) || varIndex.find(k) != varIndex.end();
        };

        while (!poseQueue_.empty() && poseQueue_.front().first < cutoff) {
            const gtsam::Key k = poseQueue_.front().second;
            poseQueue_.pop_front();
            const auto it = keyTimestamps_.find(k);
            if (it == keyTimestamps_.end())
                continue;
            if (isActive(k)) {
                marginalizableKeys.push_back(k);
            } else if (isam_.valueExists(k) || newTheta.exists(k)) {
                expiredPendingKeys.push_back(k);
            } else {
                keyTimestamps_.erase(it);
            }
        }

        // 3. Determine if any existing marginalizable key is not yet a leaf and must be re-eliminated first.
        gtsam::KeyVector existingMarginalizable;
        existingMarginalizable.reserve(marginalizableKeys.size());
        for (const gtsam::Key k : marginalizableKeys) {
            if (varIndex.find(k) != varIndex.end())
                existingMarginalizable.push_back(k);
        }
        std::unordered_set<gtsam::Key> additionalKeys;
        if (!existingMarginalizable.empty())
            additionalKeys = MarginalizationHelper::gatherAdditionalKeysToReEliminate(isam_, existingMarginalizable);
        gtsam::KeyList reEliminatedKeys = toSortedList(additionalKeys);

        // 4. Build CCOLAMD ordering constraints with guaranteed in-bounds group indices (0 <= group < n_col).
        std::optional<gtsam::FastMap<gtsam::Key, int>> constrainedKeys;
        const bool hasPersistent = !persistentKeys_.empty();

        if (!hasPersistent) {
            // Pure pose-chain mode (MATCH): skip building the full-window FastMap whenever expiring poses are already leaves.
            if (!additionalKeys.empty()) {
                gtsam::FastMap<gtsam::Key, int> groups;
                for (const auto &[k, ts] : keyTimestamps_) {
                    (void)ts;
                    if (isActive(k))
                        groups[k] = 1;
                }
                for (const gtsam::Key k : marginalizableKeys)
                    groups[k] = 0;
                constrainedKeys = std::move(groups);
            }
        } else {
            // Every key the update re-eliminates needs its group, also one re-eliminated only because it is relinearized: a key
            // without a group is ordered with the expiring poses, where COLAMD may put it before one of them. iSAM2's look-ahead
            // gives them all. It decides what to relinearize from the solution's change, so that is brought up to date first, as
            // the update itself does before it decides.
            const auto &nodes = isam_.nodes();
            isam_.getDelta();
            gtsam::ISAM2UpdateParams lookAheadParameters;
            if (!reEliminatedKeys.empty())
                lookAheadParameters.extraReelimKeys = reEliminatedKeys;
            const gtsam::KeySet affectedKeys = isam_.predictUpdateInfo(newFactors, newTheta, lookAheadParameters).first;
            size_t affectedExistingCount = 0;
            for (const gtsam::Key k : affectedKeys) {
                if (nodes.find(k) != nodes.end())
                    affectedExistingCount++;
            }
            const bool willBatch = predictsBatch(affectedExistingCount, isam_.getLinearizationPoint().size() + newTheta.size());
            updateSummary_.isBatchPredicted = willBatch;

            gtsam::FastMap<gtsam::Key, int> groups;
            if (willBatch) {
                // Full batch reorder: all active variables enter CCOLAMD. Order all poses chronologically, persistent last.
                std::vector<gtsam::Key> poses;
                std::vector<gtsam::Key> pers;
                poses.reserve(marginalizableKeys.size() + poseQueue_.size());
                for (const gtsam::Key k : marginalizableKeys)
                    poses.push_back(k);
                for (const auto &[ts, k] : poseQueue_) {
                    (void)ts;
                    if (isActive(k))
                        poses.push_back(k);
                }
                for (const gtsam::Key k : persistentKeys_) {
                    if (isActive(k))
                        pers.push_back(k);
                }
                std::sort(poses.begin(), poses.end());
                poses.erase(std::unique(poses.begin(), poses.end()), poses.end());
                const size_t nCol = poses.size() + pers.size();
                if (nCol >= 2) {
                    int grp = 0;
                    for (size_t i = 0; i < poses.size(); i++) {
                        const int b = static_cast<int>(std::min(i, nCol - 2));
                        groups[poses[i]] = b;
                        if (b + 1 > grp)
                            grp = b + 1;
                    }
                    const int pg = std::min(grp, static_cast<int>(nCol - 1));
                    for (const gtsam::Key k : pers)
                        groups[k] = pg;
                }
                // The groups count on every variable being re-eliminated. Marking them all makes that hold whichever way iSAM2
                // decides, so if its rule ever differs from predictsBatch(), the groups still fit what it orders. When the rule
                // agrees, iSAM2 re-eliminates them all anyway, and the marks change nothing.
                reEliminatedKeys.clear();
                for (const auto &[k, factorIndices] : varIndex) {
                    (void)factorIndices;
                    reEliminatedKeys.push_back(k);
                }
            } else {
                // Incremental update: iSAM2 orders exactly the affected keys, so the groups 0..n-1 of n of them are in bounds. If
                // it re-eliminates the whole graph instead, they still are, since the graph has at least as many variables.
                std::vector<gtsam::Key> margPoses;
                std::vector<gtsam::Key> normPoses;
                std::vector<gtsam::Key> pers;
                const std::unordered_set<gtsam::Key> margSet(marginalizableKeys.begin(), marginalizableKeys.end());
                for (const gtsam::Key k : affectedKeys) {
                    if (!isActive(k))
                        continue;
                    if (isPose(k)) {
                        if (margSet.count(k) > 0)
                            margPoses.push_back(k);
                        else
                            normPoses.push_back(k);
                    } else {
                        pers.push_back(k);
                    }
                }
                const size_t nAffected = margPoses.size() + normPoses.size() + pers.size();
                if (nAffected >= 2) {
                    int nextGrp = 0;
                    if (!margPoses.empty()) {
                        for (const gtsam::Key k : margPoses)
                            groups[k] = 0;
                        nextGrp = 1;
                    }
                    for (const gtsam::Key k : normPoses)
                        groups[k] = std::min(nextGrp++, static_cast<int>(nAffected - 1));
                    if (!pers.empty()) {
                        const int pg = std::min(nextGrp, static_cast<int>(nAffected - 1));
                        for (const gtsam::Key k : pers)
                            groups[k] = pg;
                    }
                }
            }
            if (!groups.empty())
                constrainedKeys = std::move(groups);
        }

        // 5. Run iSAM2 update and marginalize expired leaf poses.
        isamResult_ = isam_.update(newFactors, newTheta, gtsam::FactorIndices{}, constrainedKeys, {}, reEliminatedKeys);

        if (!isamResult_.unusedKeys.empty()) {
            for (const gtsam::Key k : isamResult_.unusedKeys)
                keyTimestamps_.erase(k);
            if (!marginalizableKeys.empty()) {
                marginalizableKeys.erase(
                        std::remove_if(marginalizableKeys.begin(), marginalizableKeys.end(),
                                       [&](gtsam::Key k) { return isamResult_.unusedKeys.exists(k); }),
                        marginalizableKeys.end());
            }
        }
        if (!expiredPendingKeys.empty()) {
            isam_.removeVariables(gtsam::KeySet(expiredPendingKeys.begin(), expiredPendingKeys.end()));
            for (const gtsam::Key k : expiredPendingKeys)
                keyTimestamps_.erase(k);
        }
        if (marginalizableKeys.empty())
            return;

        // The constraints put the expiring poses at the leaves only as far as the prediction held, and in pure pose-chain mode an
        // update without constraints may have moved a pose that was a leaf. So the tree itself is asked.
        if (!areLeaves(marginalizableKeys)) {
            moveToLeaves(marginalizableKeys);
            updateSummary_.hasMovedExpiringPosesToLeaves = true;
        }
        if (areLeaves(marginalizableKeys)) {
            marginalize(marginalizableKeys);
            for (const gtsam::Key k : marginalizableKeys)
                keyTimestamps_.erase(k);
        } else {
            // They stay in the graph, and in the queue as the oldest, so the next update tries again.
            for (const gtsam::Key k : marginalizableKeys)
                enqueuePose(keyTimestamps_.at(k), k);
            updateSummary_.postponedPoseCount = marginalizableKeys.size();
        }
    }

    void OrderedFixedLagSmoother::marginalize(const gtsam::KeyVector &leafKeys) {
        isam_.marginalizeLeaves(gtsam::FastList<gtsam::Key>(leafKeys.begin(), leafKeys.end()));
    }

    void OrderedFixedLagSmoother::addTimestamps(const KeyTimestampMap &timestamps) {
        for (const auto &[key, ts] : timestamps) {
            const auto it = keyTimestamps_.find(key);
            if (it == keyTimestamps_.end()) {
                keyTimestamps_.emplace(key, ts);
                if (isPose(key))
                    enqueuePose(ts, key);
                else
                    persistentKeys_.push_back(key);
            } else if (it->second != ts) {
                // A pose given another time moves to that time's place in the queue, so it expires by its new time.
                if (isPose(key)) {
                    const auto entry = std::find(poseQueue_.begin(), poseQueue_.end(), std::make_pair(it->second, key));
                    if (entry != poseQueue_.end())
                        poseQueue_.erase(entry);
                    enqueuePose(ts, key);
                }
                it->second = ts;
            }
            if (ts > currentTimestamp_)
                currentTimestamp_ = ts;
        }
    }

    void OrderedFixedLagSmoother::enqueuePose(double timestamp, gtsam::Key key) {
        const std::pair<double, gtsam::Key> entry(timestamp, key);
        poseQueue_.insert(std::upper_bound(poseQueue_.begin(), poseQueue_.end(), entry), entry);
    }

    bool OrderedFixedLagSmoother::areLeaves(const gtsam::KeyVector &keys) const {
        return MarginalizationHelper::gatherAdditionalKeysToReEliminate(isam_, keys).empty();
    }

    void OrderedFixedLagSmoother::moveToLeaves(const gtsam::KeyVector &keys) {
        // The constraints of gtsam::IncrementalFixedLagSmoother: every variable in one group after the keys' own. They hold for
        // whatever part of the graph iSAM2 re-eliminates, since it drops the keys it does not order.
        gtsam::FastMap<gtsam::Key, int> groups;
        for (const auto &[k, factorIndices] : isam_.getVariableIndex()) {
            (void)factorIndices;
            groups[k] = 1;
        }
        for (const gtsam::Key k : keys)
            groups[k] = 0;
        const gtsam::KeyList reEliminatedKeys = toSortedList(MarginalizationHelper::gatherAdditionalKeysToReEliminate(isam_, keys));
        isam_.update(gtsam::NonlinearFactorGraph(), gtsam::Values(), gtsam::FactorIndices{}, groups, {}, reEliminatedKeys);
    }
}
