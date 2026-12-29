#include "gtsamlocalizer/BayesTreeCovariance.h"

#include "gtsamlocalizer/CameraModel.h"

#include <gtsam/linear/GaussianConditional.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2Clique.h>
#include <gtsam/nonlinear/Marginals.h>

#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace gtsamlocalizer::BayesTreeCovariance {
    namespace {
        struct CliqueInfo {
            const gtsam::ISAM2Clique *clique = nullptr;
            size_t depth = 0;
            gtsam::Key firstFrontal = 0;
        };

        /**
         * Collects every clique on the union of ancestor paths from queryKeys to the roots, ordered deterministically
         * bottom-up (greatest depth first, tie-broken by first frontal key) so every child is processed before its parent.
         */
        bool collectAncestorCliquesBottomUp(const gtsam::ISAM2 &isam, const gtsam::KeyVector &queryKeys,
                                            std::vector<CliqueInfo> &orderedCliques) {
            const auto &nodes = isam.nodes();
            std::unordered_map<const gtsam::ISAM2Clique *, size_t> depthByClique;
            depthByClique.reserve(queryKeys.size() * 4);

            std::vector<const gtsam::ISAM2Clique *> chain;
            auto computeDepth = [&](const gtsam::ISAM2Clique *clique) -> size_t {
                chain.clear();
                const gtsam::ISAM2Clique *cur = clique;
                while (cur != nullptr) {
                    const auto it = depthByClique.find(cur);
                    if (it != depthByClique.end()) {
                        size_t d = it->second;
                        for (auto rit = chain.rbegin(); rit != chain.rend(); ++rit)
                            depthByClique[*rit] = ++d;
                        return depthByClique[clique];
                    }
                    chain.push_back(cur);
                    cur = cur->parent().get();
                }
                size_t d = 0;
                for (auto rit = chain.rbegin(); rit != chain.rend(); ++rit) {
                    depthByClique[*rit] = d++;
                }
                return depthByClique[clique];
            };

            for (const gtsam::Key key : queryKeys) {
                const auto nodeIt = nodes.find(key);
                if (nodeIt == nodes.end() || nodeIt->second == nullptr)
                    return false;
                computeDepth(nodeIt->second.get());
            }

            orderedCliques.clear();
            orderedCliques.reserve(depthByClique.size());
            for (const auto &[clique, depth] : depthByClique) {
                const auto &cond = clique->conditional();
                if (!cond || cond->nrFrontals() == 0)
                    return false;
                if (cond->get_model() && cond->get_model()->isConstrained())
                    return false;
                orderedCliques.push_back({clique, depth, *cond->beginFrontals()});
            }

            std::sort(orderedCliques.begin(), orderedCliques.end(), [](const CliqueInfo &a, const CliqueInfo &b) {
                if (a.depth != b.depth)
                    return a.depth > b.depth;
                return a.firstFrontal < b.firstFrontal;
            });
            return true;
        }

        Eigen::Index getKeyDimension(const gtsam::ISAM2 &isam, gtsam::Key key) {
            const auto nodeIt = isam.nodes().find(key);
            if (nodeIt == isam.nodes().end() || !nodeIt->second || !nodeIt->second->conditional())
                return -1;
            const auto &cond = nodeIt->second->conditional();
            for (auto it = cond->beginFrontals(); it != cond->endFrontals(); ++it) {
                if (*it == key)
                    return static_cast<Eigen::Index>(cond->getDim(it));
            }
            return -1;
        }

        /**
         * Sparse-column RHS entry for multi-key queries: stores ONLY the query indices that have propagated
         * into this key so far, eliminating dense zero-column triangular solves and parent updates on unrelated subtrees.
         */
        struct SparseRhs {
            std::vector<uint32_t> activeQueries; ///< Strictly sorted query indices with non-zero columns.
            std::vector<Eigen::Index> localOffsets; ///< Column offset of each active query in `data`.
            gtsam::Matrix data; ///< (keyDim x activeCols)
        };

        void accumulateSparseRhs(SparseRhs &dst,
                                 const std::vector<uint32_t> &srcQueries,
                                 const std::vector<Eigen::Index> &srcOffsets,
                                 const std::vector<Eigen::Index> &queryDims,
                                 const gtsam::Matrix &contrib) {
            if (dst.activeQueries.empty()) {
                dst.activeQueries = srcQueries;
                dst.localOffsets = srcOffsets;
                dst.data = contrib;
                return;
            }
            if (dst.activeQueries == srcQueries) {
                dst.data.noalias() += contrib;
                return;
            }
            // Merge sorted active query lists.
            std::vector<uint32_t> mergedQueries;
            mergedQueries.reserve(dst.activeQueries.size() + srcQueries.size());
            std::vector<Eigen::Index> mergedOffsets;
            mergedOffsets.reserve(dst.activeQueries.size() + srcQueries.size());

            size_t i = 0, j = 0;
            Eigen::Index totalCols = 0;
            while (i < dst.activeQueries.size() || j < srcQueries.size()) {
                uint32_t q;
                if (j >= srcQueries.size() || (i < dst.activeQueries.size() && dst.activeQueries[i] < srcQueries[j])) {
                    q = dst.activeQueries[i++];
                } else if (i >= dst.activeQueries.size() || srcQueries[j] < dst.activeQueries[i]) {
                    q = srcQueries[j++];
                } else {
                    q = dst.activeQueries[i++];
                    j++;
                }
                mergedQueries.push_back(q);
                mergedOffsets.push_back(totalCols);
                totalCols += queryDims[q];
            }

            gtsam::Matrix merged = gtsam::Matrix::Zero(dst.data.rows(), totalCols);
            size_t m = 0;
            for (size_t a = 0; a < dst.activeQueries.size(); a++) {
                while (mergedQueries[m] < dst.activeQueries[a]) m++;
                const Eigen::Index d = queryDims[dst.activeQueries[a]];
                merged.middleCols(mergedOffsets[m], d) = dst.data.middleCols(dst.localOffsets[a], d);
            }
            m = 0;
            for (size_t b = 0; b < srcQueries.size(); b++) {
                while (mergedQueries[m] < srcQueries[b]) m++;
                const Eigen::Index d = queryDims[srcQueries[b]];
                merged.middleCols(mergedOffsets[m], d).noalias() += contrib.middleCols(srcOffsets[b], d);
            }
            dst.activeQueries = std::move(mergedQueries);
            dst.localOffsets = std::move(mergedOffsets);
            dst.data = std::move(merged);
        }

        /** The cliques from a key to the root that are reserved for at once; a longer chain only allocates again. */
        constexpr size_t EXPECTED_CHAIN_LENGTH = 32;

        /**
         * The right-hand side of one key on the way to the root, for a query of one pose, which has 6 columns. The keys are searched in
         * order, as a chain holds few. The rows are the key's dimension: most keys are poses, with 6, and the largest is a camera's
         * intrinsics, so the matrix is stored inside the struct up to that many rows.
         */
        struct FlatRhs6 {
            gtsam::Key key = 0;
            Eigen::Index rows = 0;
            Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::ColMajor, CameraModel::INTRINSICS_DIMENSION, 6> mat;
        };
    }

    std::optional<gtsam::Matrix> detail::calculateSingleKeyCovariance(const gtsam::ISAM2 &isam, gtsam::Key key) {
        const auto nodeIt = isam.nodes().find(key);
        if (nodeIt == isam.nodes().end() || nodeIt->second == nullptr)
            return std::nullopt;
        const Eigen::Index keyDim = getKeyDimension(isam, key);
        if (keyDim <= 0)
            return std::nullopt;

        // Walk up the single chain from clique(key) to root.
        std::vector<const gtsam::ISAM2Clique *> chain;
        chain.reserve(EXPECTED_CHAIN_LENGTH);
        for (const gtsam::ISAM2Clique *cur = nodeIt->second.get(); cur != nullptr; cur = cur->parent().get()) {
            const auto &cond = cur->conditional();
            if (!cond || (cond->get_model() && cond->get_model()->isConstrained()))
                return std::nullopt;
            chain.push_back(cur);
        }

        // A pose, of the robot or of a tag: its 6 columns have a fixed size, and the keys on the chain are searched in a short list.
        if (keyDim == 6) {
            std::vector<FlatRhs6> active;
            active.reserve(EXPECTED_CHAIN_LENGTH);
            active.push_back({key, 6, Eigen::Matrix<double, 6, 6>::Identity()});

            auto findActive = [&](gtsam::Key k) -> size_t {
                for (size_t i = 0; i < active.size(); i++) {
                    if (active[i].key == k) return i;
                }
                return active.size();
            };

            Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
            Eigen::Matrix<double, Eigen::Dynamic, 6> rhsFrontal;
            Eigen::Matrix<double, Eigen::Dynamic, 6> scaledZ;
            Eigen::Matrix<double, Eigen::Dynamic, 6> parentProd;

            for (const gtsam::ISAM2Clique *clique : chain) {
                const auto &cond = clique->conditional();
                const Eigen::Index frontalDim = cond->R().cols();
                if (cond->R().rows() != frontalDim)
                    return std::nullopt;

                Eigen::Index firstRow = frontalDim;
                Eigen::Index rowOffset = 0;
                std::vector<std::pair<Eigen::Index, FlatRhs6>> matched;
                for (auto it = cond->beginFrontals(); it != cond->endFrontals(); ++it) {
                    const Eigen::Index dim = static_cast<Eigen::Index>(cond->getDim(it));
                    const size_t idx = findActive(*it);
                    if (idx < active.size()) {
                        if (rowOffset < firstRow)
                            firstRow = rowOffset;
                        matched.emplace_back(rowOffset, std::move(active[idx]));
                        // Swap-erase from flat vector in O(1).
                        if (idx + 1 < active.size())
                            active[idx] = std::move(active.back());
                        active.pop_back();
                    }
                    rowOffset += dim;
                }
                if (matched.empty())
                    continue;

                const Eigen::Index activeRows = frontalDim - firstRow;
                rhsFrontal.setZero(activeRows, 6);
                for (const auto &[rOff, entry] : matched)
                    rhsFrontal.middleRows(rOff - firstRow, entry.rows) = entry.mat;

                cond->R().bottomRightCorner(activeRows, activeRows).transpose().triangularView<Eigen::Lower>().solveInPlace(rhsFrontal);

                for (auto it = cond->beginParents(); it != cond->endParents(); ++it) {
                    const gtsam::Key pKey = *it;
                    const Eigen::Index pDim = static_cast<Eigen::Index>(cond->getDim(it));
                    const size_t idx = findActive(pKey);
                    if (pDim <= 12) {
                        if (idx == active.size()) {
                            FlatRhs6 entry;
                            entry.key = pKey;
                            entry.rows = pDim;
                            entry.mat.resize(pDim, 6);
                            entry.mat.noalias() = -(cond->S(it).bottomRows(activeRows).transpose() * rhsFrontal);
                            active.push_back(std::move(entry));
                        } else {
                            active[idx].mat.noalias() -= cond->S(it).bottomRows(activeRows).transpose() * rhsFrontal;
                        }
                    } else {
                        // Fall back to general path if any variable dimension exceeds 12.
                        return std::nullopt;
                    }
                }

                const auto &model = cond->get_model();
                if (model && !model->isUnit()) {
                    scaledZ.noalias() = model->sigmasRef().tail(activeRows).asDiagonal() * rhsFrontal;
                    covariance.noalias() += scaledZ.transpose() * scaledZ;
                } else {
                    covariance.noalias() += rhsFrontal.transpose() * rhsFrontal;
                }
            }

            if (!covariance.allFinite())
                return std::nullopt;
            return gtsam::Matrix(0.5 * (covariance + covariance.transpose()));
        }

        // General dimension path (e.g., 1-DOF time offset / scale or 12-DOF intrinsics).
        std::unordered_map<gtsam::Key, gtsam::Matrix> rhsByKey;
        rhsByKey.reserve(chain.size() * 4);
        rhsByKey.emplace(key, gtsam::Matrix::Identity(keyDim, keyDim));

        gtsam::Matrix covariance = gtsam::Matrix::Zero(keyDim, keyDim);
        gtsam::Matrix rhsFrontal;
        gtsam::Matrix scaledZ;

        for (const gtsam::ISAM2Clique *clique : chain) {
            const auto &cond = clique->conditional();
            const Eigen::Index frontalDim = cond->R().cols();
            if (cond->R().rows() != frontalDim)
                return std::nullopt;

            std::vector<std::pair<Eigen::Index, gtsam::Matrix>> matched;
            Eigen::Index rowOffset = 0;
            for (auto it = cond->beginFrontals(); it != cond->endFrontals(); ++it) {
                const Eigen::Index dim = static_cast<Eigen::Index>(cond->getDim(it));
                const auto rhsIt = rhsByKey.find(*it);
                if (rhsIt != rhsByKey.end()) {
                    matched.emplace_back(rowOffset, std::move(rhsIt->second));
                    rhsByKey.erase(rhsIt);
                }
                rowOffset += dim;
            }
            if (matched.empty())
                continue;

            const Eigen::Index firstRow = matched.front().first;
            const Eigen::Index activeRows = frontalDim - firstRow;
            rhsFrontal.setZero(activeRows, keyDim);
            for (const auto &[rOff, mat] : matched)
                rhsFrontal.middleRows(rOff - firstRow, mat.rows()) = mat;

            cond->R().bottomRightCorner(activeRows, activeRows).transpose().triangularView<Eigen::Lower>().solveInPlace(rhsFrontal);

            for (auto it = cond->beginParents(); it != cond->endParents(); ++it) {
                auto [entry, inserted] = rhsByKey.try_emplace(*it);
                if (inserted) {
                    entry->second.noalias() = -(cond->S(it).bottomRows(activeRows).transpose() * rhsFrontal);
                } else {
                    entry->second.noalias() -= cond->S(it).bottomRows(activeRows).transpose() * rhsFrontal;
                }
            }

            const auto &model = cond->get_model();
            if (model && !model->isUnit()) {
                scaledZ.noalias() = model->sigmasRef().tail(activeRows).asDiagonal() * rhsFrontal;
                covariance.noalias() += scaledZ.transpose() * scaledZ;
            } else {
                covariance.noalias() += rhsFrontal.transpose() * rhsFrontal;
            }
        }

        if (!covariance.allFinite())
            return std::nullopt;
        return 0.5 * (covariance + covariance.transpose());
    }

    std::optional<gtsam::Matrix> detail::calculateJointCovariance(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys) {
        if (keys.empty())
            return gtsam::Matrix();
        if (keys.size() == 1)
            return calculateSingleKeyCovariance(isam, keys.front());

        std::vector<CliqueInfo> orderedCliques;
        if (!collectAncestorCliquesBottomUp(isam, keys, orderedCliques))
            return std::nullopt;

        std::vector<Eigen::Index> dims(keys.size());
        std::vector<Eigen::Index> offsets(keys.size());
        Eigen::Index totalDim = 0;
        for (size_t i = 0; i < keys.size(); i++) {
            const Eigen::Index d = getKeyDimension(isam, keys[i]);
            if (d <= 0)
                return std::nullopt;
            dims[i] = d;
            offsets[i] = totalDim;
            totalDim += d;
        }

        std::unordered_map<gtsam::Key, SparseRhs> rhsByKey;
        rhsByKey.reserve(orderedCliques.size() * 4);
        for (size_t i = 0; i < keys.size(); i++) {
            const uint32_t qi = static_cast<uint32_t>(i);
            const gtsam::Matrix eye = gtsam::Matrix::Identity(dims[i], dims[i]);
            accumulateSparseRhs(rhsByKey[keys[i]], {qi}, {0}, dims, eye);
        }

        gtsam::Matrix covariance = gtsam::Matrix::Zero(totalDim, totalDim);
        gtsam::Matrix rhsFrontal;
        gtsam::Matrix scaledZ;
        gtsam::Matrix parentContrib;
        std::vector<uint32_t> cliqueQueries;
        std::vector<Eigen::Index> cliqueOffsets;
        std::vector<std::pair<Eigen::Index, SparseRhs>> frontalEntries;

        for (const CliqueInfo &info : orderedCliques) {
            const auto &cond = info.clique->conditional();
            const Eigen::Index frontalDim = cond->R().cols();
            if (cond->R().rows() != frontalDim)
                return std::nullopt;

            frontalEntries.clear();
            cliqueQueries.clear();
            Eigen::Index rowOffset = 0;
            for (auto it = cond->beginFrontals(); it != cond->endFrontals(); ++it) {
                const Eigen::Index dim = static_cast<Eigen::Index>(cond->getDim(it));
                const auto rhsIt = rhsByKey.find(*it);
                if (rhsIt != rhsByKey.end()) {
                    for (uint32_t q : rhsIt->second.activeQueries)
                        cliqueQueries.push_back(q);
                    frontalEntries.emplace_back(rowOffset, std::move(rhsIt->second));
                    rhsByKey.erase(rhsIt);
                }
                rowOffset += dim;
            }
            if (frontalEntries.empty())
                continue;

            std::sort(cliqueQueries.begin(), cliqueQueries.end());
            cliqueQueries.erase(std::unique(cliqueQueries.begin(), cliqueQueries.end()), cliqueQueries.end());
            cliqueOffsets.resize(cliqueQueries.size());
            Eigen::Index activeCols = 0;
            for (size_t i = 0; i < cliqueQueries.size(); i++) {
                cliqueOffsets[i] = activeCols;
                activeCols += dims[cliqueQueries[i]];
            }

            const Eigen::Index firstRow = frontalEntries.front().first;
            const Eigen::Index activeRows = frontalDim - firstRow;
            rhsFrontal.setZero(activeRows, activeCols);
            for (const auto &[rOff, entry] : frontalEntries) {
                size_t m = 0;
                for (size_t a = 0; a < entry.activeQueries.size(); a++) {
                    const uint32_t q = entry.activeQueries[a];
                    while (cliqueQueries[m] < q) m++;
                    const Eigen::Index d = dims[q];
                    rhsFrontal.block(rOff - firstRow, cliqueOffsets[m], entry.data.rows(), d) =
                            entry.data.middleCols(entry.localOffsets[a], d);
                }
            }

            cond->R().bottomRightCorner(activeRows, activeRows).transpose().triangularView<Eigen::Lower>().solveInPlace(rhsFrontal);

            for (auto it = cond->beginParents(); it != cond->endParents(); ++it) {
                parentContrib.noalias() = -(cond->S(it).bottomRows(activeRows).transpose() * rhsFrontal);
                accumulateSparseRhs(rhsByKey[*it], cliqueQueries, cliqueOffsets, dims, parentContrib);
            }

            const auto &model = cond->get_model();
            const gtsam::Matrix *zPtr = &rhsFrontal;
            if (model && !model->isUnit()) {
                scaledZ.noalias() = model->sigmasRef().tail(activeRows).asDiagonal() * rhsFrontal;
                zPtr = &scaledZ;
            }

            if (activeCols == totalDim && cliqueQueries.size() == keys.size()) {
                covariance.noalias() += zPtr->transpose() * (*zPtr);
            } else {
                const gtsam::Matrix localCov = zPtr->transpose() * (*zPtr);
                for (size_t i = 0; i < cliqueQueries.size(); i++) {
                    const uint32_t qi = cliqueQueries[i];
                    const Eigen::Index di = dims[qi];
                    for (size_t j = i; j < cliqueQueries.size(); j++) {
                        const uint32_t qj = cliqueQueries[j];
                        const Eigen::Index dj = dims[qj];
                        const auto block = localCov.block(cliqueOffsets[i], cliqueOffsets[j], di, dj);
                        covariance.block(offsets[qi], offsets[qj], di, dj).noalias() += block;
                        if (i != j)
                            covariance.block(offsets[qj], offsets[qi], dj, di).noalias() += block.transpose();
                    }
                }
            }
        }

        if (!covariance.allFinite())
            return std::nullopt;
        return 0.5 * (covariance + covariance.transpose());
    }

    bool detail::calculateMarginalCovariances(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys,
                                              std::map<gtsam::Key, gtsam::Matrix> &covariances) {
        if (keys.empty())
            return true;

        std::vector<CliqueInfo> orderedCliques;
        if (!collectAncestorCliquesBottomUp(isam, keys, orderedCliques))
            return false;

        std::vector<Eigen::Index> dims(keys.size());
        for (size_t i = 0; i < keys.size(); i++) {
            const Eigen::Index d = getKeyDimension(isam, keys[i]);
            if (d <= 0)
                return false;
            dims[i] = d;
        }

        std::unordered_map<gtsam::Key, SparseRhs> rhsByKey;
        rhsByKey.reserve(orderedCliques.size() * 4);
        std::vector<gtsam::Matrix> diagCovs(keys.size());
        for (size_t i = 0; i < keys.size(); i++) {
            diagCovs[i] = gtsam::Matrix::Zero(dims[i], dims[i]);
            const uint32_t qi = static_cast<uint32_t>(i);
            const gtsam::Matrix eye = gtsam::Matrix::Identity(dims[i], dims[i]);
            accumulateSparseRhs(rhsByKey[keys[i]], {qi}, {0}, dims, eye);
        }

        gtsam::Matrix rhsFrontal;
        gtsam::Matrix scaledZ;
        gtsam::Matrix parentContrib;
        std::vector<uint32_t> cliqueQueries;
        std::vector<Eigen::Index> cliqueOffsets;
        std::vector<std::pair<Eigen::Index, SparseRhs>> frontalEntries;

        for (const CliqueInfo &info : orderedCliques) {
            const auto &cond = info.clique->conditional();
            const Eigen::Index frontalDim = cond->R().cols();
            if (cond->R().rows() != frontalDim)
                return false;

            frontalEntries.clear();
            cliqueQueries.clear();
            Eigen::Index rowOffset = 0;
            for (auto it = cond->beginFrontals(); it != cond->endFrontals(); ++it) {
                const Eigen::Index dim = static_cast<Eigen::Index>(cond->getDim(it));
                const auto rhsIt = rhsByKey.find(*it);
                if (rhsIt != rhsByKey.end()) {
                    for (uint32_t q : rhsIt->second.activeQueries)
                        cliqueQueries.push_back(q);
                    frontalEntries.emplace_back(rowOffset, std::move(rhsIt->second));
                    rhsByKey.erase(rhsIt);
                }
                rowOffset += dim;
            }
            if (frontalEntries.empty())
                continue;

            std::sort(cliqueQueries.begin(), cliqueQueries.end());
            cliqueQueries.erase(std::unique(cliqueQueries.begin(), cliqueQueries.end()), cliqueQueries.end());
            cliqueOffsets.resize(cliqueQueries.size());
            Eigen::Index activeCols = 0;
            for (size_t i = 0; i < cliqueQueries.size(); i++) {
                cliqueOffsets[i] = activeCols;
                activeCols += dims[cliqueQueries[i]];
            }

            // In a root clique (no parents), each query q has zeros above its first active frontal row r0.
            // Because R^T is lower-triangular, solving only the trailing (frontalDim - r0) x (frontalDim - r0)
            // block per distinct starting row r0 is bit-exact and cuts root-clique FLOPs ~3x when many keys
            // live in the root (e.g., 32 estimated tags in learn-full).
            const auto &model = cond->get_model();
            const bool hasNonUnitModel = model && !model->isUnit();
            if (cond->nrParents() == 0 && frontalEntries.size() > 1) {
                std::vector<Eigen::Index> queryFirstRow(cliqueQueries.size(), frontalDim);
                for (const auto &[rOff, entry] : frontalEntries) {
                    size_t m = 0;
                    for (uint32_t q : entry.activeQueries) {
                        while (cliqueQueries[m] < q) m++;
                        if (rOff < queryFirstRow[m])
                            queryFirstRow[m] = rOff;
                    }
                }
                std::vector<size_t> order(cliqueQueries.size());
                for (size_t i = 0; i < order.size(); i++)
                    order[i] = i;
                std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
                    if (queryFirstRow[a] != queryFirstRow[b])
                        return queryFirstRow[a] < queryFirstRow[b];
                    return cliqueQueries[a] < cliqueQueries[b];
                });

                std::vector<Eigen::Index> localColByQuery(cliqueQueries.size(), -1);
                size_t groupBegin = 0;
                while (groupBegin < order.size()) {
                    const Eigen::Index r0 = queryFirstRow[order[groupBegin]];
                    size_t groupEnd = groupBegin;
                    Eigen::Index groupCols = 0;
                    while (groupEnd < order.size() && queryFirstRow[order[groupEnd]] == r0) {
                        const size_t qIdx = order[groupEnd];
                        localColByQuery[qIdx] = groupCols;
                        groupCols += dims[cliqueQueries[qIdx]];
                        groupEnd++;
                    }

                    const Eigen::Index activeRows = frontalDim - r0;
                    rhsFrontal.setZero(activeRows, groupCols);
                    for (const auto &[rOff, entry] : frontalEntries) {
                        if (rOff < r0)
                            continue;
                        size_t m = 0;
                        for (size_t a = 0; a < entry.activeQueries.size(); a++) {
                            const uint32_t q = entry.activeQueries[a];
                            while (cliqueQueries[m] < q) m++;
                            const Eigen::Index localCol = localColByQuery[m];
                            if (localCol >= 0) {
                                const Eigen::Index d = dims[q];
                                rhsFrontal.block(rOff - r0, localCol, entry.data.rows(), d) =
                                        entry.data.middleCols(entry.localOffsets[a], d);
                            }
                        }
                    }

                    cond->R().bottomRightCorner(activeRows, activeRows).transpose().triangularView<Eigen::Lower>().solveInPlace(rhsFrontal);

                    const gtsam::Matrix *zPtr = &rhsFrontal;
                    if (hasNonUnitModel) {
                        scaledZ.noalias() = model->sigmasRef().tail(activeRows).asDiagonal() * rhsFrontal;
                        zPtr = &scaledZ;
                    }
                    for (size_t g = groupBegin; g < groupEnd; g++) {
                        const size_t qIdx = order[g];
                        const uint32_t qi = cliqueQueries[qIdx];
                        const auto slice = zPtr->middleCols(localColByQuery[qIdx], dims[qi]);
                        diagCovs[qi].noalias() += slice.transpose() * slice;
                        localColByQuery[qIdx] = -1;
                    }
                    groupBegin = groupEnd;
                }
                continue;
            }

            const Eigen::Index firstRow = frontalEntries.front().first;
            const Eigen::Index activeRows = frontalDim - firstRow;
            rhsFrontal.setZero(activeRows, activeCols);
            for (const auto &[rOff, entry] : frontalEntries) {
                size_t m = 0;
                for (size_t a = 0; a < entry.activeQueries.size(); a++) {
                    const uint32_t q = entry.activeQueries[a];
                    while (cliqueQueries[m] < q) m++;
                    const Eigen::Index d = dims[q];
                    rhsFrontal.block(rOff - firstRow, cliqueOffsets[m], entry.data.rows(), d) =
                            entry.data.middleCols(entry.localOffsets[a], d);
                }
            }

            cond->R().bottomRightCorner(activeRows, activeRows).transpose().triangularView<Eigen::Lower>().solveInPlace(rhsFrontal);

            for (auto it = cond->beginParents(); it != cond->endParents(); ++it) {
                parentContrib.noalias() = -(cond->S(it).bottomRows(activeRows).transpose() * rhsFrontal);
                accumulateSparseRhs(rhsByKey[*it], cliqueQueries, cliqueOffsets, dims, parentContrib);
            }

            const gtsam::Matrix *zPtr = &rhsFrontal;
            if (hasNonUnitModel) {
                scaledZ.noalias() = model->sigmasRef().tail(activeRows).asDiagonal() * rhsFrontal;
                zPtr = &scaledZ;
            }
            for (size_t i = 0; i < cliqueQueries.size(); i++) {
                const uint32_t qi = cliqueQueries[i];
                const auto slice = zPtr->middleCols(cliqueOffsets[i], dims[qi]);
                diagCovs[qi].noalias() += slice.transpose() * slice;
            }
        }

        for (size_t i = 0; i < keys.size(); i++) {
            if (!diagCovs[i].allFinite())
                return false;
            covariances[keys[i]] = 0.5 * (diagCovs[i] + diagCovs[i].transpose());
        }
        return true;
    }

    gtsam::Matrix calculateMarginalCovariance(const gtsam::ISAM2 &isam, gtsam::Key key) {
        const std::optional<gtsam::Matrix> covariance = detail::calculateSingleKeyCovariance(isam, key);
        return covariance.has_value() ? covariance.value() : isam.marginalCovariance(key);
    }

    gtsam::Matrix calculateJointCovariance(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys) {
        const std::optional<gtsam::Matrix> covariance = detail::calculateJointCovariance(isam, keys);
        if (covariance.has_value())
            return covariance.value();

        const gtsam::JointMarginal jointMarginal = isam.jointMarginalCovariance(keys);
        std::vector<Eigen::Index> offsets;
        Eigen::Index dimension = 0;
        for (const gtsam::Key key : keys) {
            offsets.push_back(dimension);
            dimension += getKeyDimension(isam, key);
        }
        offsets.push_back(dimension);
        gtsam::Matrix jointCovariance(dimension, dimension);
        for (size_t row = 0; row < keys.size(); row++)
            for (size_t column = 0; column < keys.size(); column++)
                jointCovariance.block(offsets[row], offsets[column], offsets[row + 1] - offsets[row], offsets[column + 1] - offsets[column]) =
                        jointMarginal(keys[row], keys[column]);
        return jointCovariance;
    }

    std::map<gtsam::Key, gtsam::Matrix> calculateMarginalCovariances(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys) {
        std::map<gtsam::Key, gtsam::Matrix> covariances;
        if (detail::calculateMarginalCovariances(isam, keys, covariances))
            return covariances;

        // Each key's own block of the joint covariance; whatever the tree gave before it stopped is replaced.
        covariances.clear();
        const gtsam::Matrix jointCovariance = calculateJointCovariance(isam, keys);
        Eigen::Index offset = 0;
        for (const gtsam::Key key : keys) {
            const Eigen::Index dimension = getKeyDimension(isam, key);
            covariances[key] = jointCovariance.block(offset, offset, dimension, dimension);
            offset += dimension;
        }
        return covariances;
    }
}
