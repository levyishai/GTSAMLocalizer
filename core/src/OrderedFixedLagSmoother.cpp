#include "gtsamlocalizer/OrderedFixedLagSmoother.h"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/BayesTreeMarginalizationHelper.h>

#include <algorithm>
#include <optional>
#include <unordered_set>
#include <vector>

namespace gtsamlocalizer {
    OrderedFixedLagSmoother::OrderedFixedLagSmoother(double smootherLag, const gtsam::ISAM2Params &parameters)
            : smootherLag_(smootherLag), isam_(parameters) {
    }

    void OrderedFixedLagSmoother::update(const gtsam::NonlinearFactorGraph &newFactors,
                                         const gtsam::Values &newTheta,
                                         const KeyTimestampMap &timestamps) {
        // 1. Update timestamp registry and classify new pose vs persistent keys.
        for (const auto &[key, ts] : timestamps) {
            const auto it = keyTimestamps_.find(key);
            if (it != keyTimestamps_.end()) {
                it->second = ts;
            } else {
                keyTimestamps_.emplace(key, ts);
                if (gtsam::Symbol(key).chr() == 'x')
                    poseQueue_.emplace_back(ts, key);
                else
                    persistentKeys_.push_back(key);
            }
            if (ts > currentTimestamp_)
                currentTimestamp_ = ts;
        }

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
            if (it == keyTimestamps_.end() || it->second >= cutoff)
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
        if (!existingMarginalizable.empty()) {
            additionalKeys = gtsam::BayesTreeMarginalizationHelper<gtsam::ISAM2>::gatherAdditionalKeysToReEliminate(
                    isam_, existingMarginalizable);
        }
        std::vector<gtsam::Key> sortedAdditional(additionalKeys.begin(), additionalKeys.end());
        std::sort(sortedAdditional.begin(), sortedAdditional.end());
        const gtsam::KeyList additionalMarked(sortedAdditional.begin(), sortedAdditional.end());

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
            // Collect keys guaranteed to be re-eliminated (existing Bayes-tree ancestors + new factor keys).
            std::unordered_set<gtsam::Key> aff;
            std::unordered_set<gtsam::Key> existingAff;
            const auto &nodes = isam_.nodes();
            const auto addAncestors = [&](gtsam::Key k) {
                if (!isActive(k))
                    return;
                aff.insert(k);
                const auto it = nodes.find(k);
                if (it == nodes.end() || !it->second)
                    return;
                const gtsam::ISAM2Clique *cur = it->second.get();
                while (cur != nullptr) {
                    const auto &cond = cur->conditional();
                    if (!cond)
                        break;
                    bool allIn = true;
                    for (const gtsam::Key fk : cond->frontals()) {
                        aff.insert(fk);
                        if (existingAff.insert(fk).second)
                            allIn = false;
                    }
                    if (allIn)
                        break;
                    cur = cur->parent().get();
                }
            };
            for (const gtsam::Key k : newFactorKeys)
                addAncestors(k);
            for (const gtsam::Key k : additionalKeys)
                addAncestors(k);

            // Match ISAM2::recalculate()'s exact batch reorder criterion (existing frontals >= 0.65 * total vars after add).
            const size_t totalVarsAfterAdd = isam_.getLinearizationPoint().size() + newTheta.size();
            bool willBatch = static_cast<double>(existingAff.size()) >= static_cast<double>(totalVarsAfterAdd) * 0.65;

            if (!willBatch && isam_.params().enableRelinearization &&
                ((updateCount_ + 1) % static_cast<size_t>(std::max(1, isam_.params().relinearizeSkip)) == 0)) {
                gtsam::ISAM2UpdateParams up;
                if (!additionalMarked.empty())
                    up.extraReelimKeys = additionalMarked;
                const auto [predAff, predBatchUnused] = isam_.predictUpdateInfo(newFactors, newTheta, up);
                (void)predBatchUnused;
                size_t predExisting = 0;
                for (const gtsam::Key k : predAff) {
                    if (nodes.find(k) != nodes.end())
                        predExisting++;
                }
                if (static_cast<double>(predExisting) >= static_cast<double>(totalVarsAfterAdd) * 0.65)
                    willBatch = true;
            }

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
            } else {
                // Incremental update: every key in `aff` is guaranteed in affectedFactorsVarIndex, so n_col >= aff.size().
                std::vector<gtsam::Key> margPoses;
                std::vector<gtsam::Key> normPoses;
                std::vector<gtsam::Key> pers;
                const std::unordered_set<gtsam::Key> margSet(marginalizableKeys.begin(), marginalizableKeys.end());
                for (const gtsam::Key k : aff) {
                    if (gtsam::Symbol(k).chr() == 'x') {
                        if (margSet.count(k) > 0)
                            margPoses.push_back(k);
                        else
                            normPoses.push_back(k);
                    } else {
                        pers.push_back(k);
                    }
                }
                std::sort(margPoses.begin(), margPoses.end());
                std::sort(normPoses.begin(), normPoses.end());
                const size_t nGuaranteed = margPoses.size() + normPoses.size() + pers.size();
                if (nGuaranteed >= 2) {
                    int nextGrp = 0;
                    if (!margPoses.empty()) {
                        for (const gtsam::Key k : margPoses)
                            groups[k] = 0;
                        nextGrp = 1;
                    }
                    for (const gtsam::Key k : normPoses)
                        groups[k] = std::min(nextGrp++, static_cast<int>(nGuaranteed - 1));
                    if (!pers.empty()) {
                        const int pg = std::min(nextGrp, static_cast<int>(nGuaranteed - 1));
                        for (const gtsam::Key k : pers)
                            groups[k] = pg;
                    }
                }
            }
            if (!groups.empty())
                constrainedKeys = std::move(groups);
        }

        // 5. Run iSAM2 update and marginalize expired leaf poses.
        updateCount_++;
        isamResult_ = isam_.update(newFactors, newTheta, gtsam::FactorIndices{}, constrainedKeys, {}, additionalMarked);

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
        if (!marginalizableKeys.empty()) {
            const gtsam::FastList<gtsam::Key> leafKeys(marginalizableKeys.begin(), marginalizableKeys.end());
            isam_.marginalizeLeaves(leafKeys);
            for (const gtsam::Key k : marginalizableKeys)
                keyTimestamps_.erase(k);
        }
    }
}
