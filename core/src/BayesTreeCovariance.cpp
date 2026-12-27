#include "gtsamlocalizer/BayesTreeCovariance.h"

#include <gtsam/linear/GaussianConditional.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2Clique.h>
#include <gtsam/nonlinear/Marginals.h>

#include <algorithm>
#include <optional>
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

            auto computeDepth = [&](const gtsam::ISAM2Clique *clique) -> size_t {
                std::vector<const gtsam::ISAM2Clique *> chain;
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
         * Solves one clique's part of R^T Z = E: takes the right-hand sides waiting for the clique's frontal keys, solves them against the
         * clique's R, and leaves what the solution passes up to each separator key (-S^T Z) waiting for the ancestor that holds it.
         *
         * @param rhsByKey the right-hand sides waiting for their keys' cliques, each with one column per queried dimension
         * @param solution set to the clique's Z
         * @return false if nothing waited for the clique, so its Z is zero and it adds nothing to any covariance
         */
        bool solveClique(const gtsam::GaussianConditional &cond, Eigen::Index columnCount,
                         std::unordered_map<gtsam::Key, gtsam::Matrix> &rhsByKey, gtsam::Matrix &solution) {
            solution.setZero(cond.R().cols(), columnCount);
            bool hasNonZero = false;
            Eigen::Index rowOffset = 0;
            for (auto it = cond.beginFrontals(); it != cond.endFrontals(); ++it) {
                const Eigen::Index dim = static_cast<Eigen::Index>(cond.getDim(it));
                const auto rhsIt = rhsByKey.find(*it);
                if (rhsIt != rhsByKey.end()) {
                    solution.middleRows(rowOffset, dim) = rhsIt->second;
                    rhsByKey.erase(rhsIt);
                    hasNonZero = true;
                }
                rowOffset += dim;
            }
            if (!hasNonZero)
                return false;

            cond.R().transpose().triangularView<Eigen::Lower>().solveInPlace(solution);

            for (auto it = cond.beginParents(); it != cond.endParents(); ++it) {
                auto [entry, inserted] = rhsByKey.try_emplace(*it);
                if (inserted)
                    entry->second.noalias() = -(cond.S(it).transpose() * solution);
                else
                    entry->second.noalias() -= cond.S(it).transpose() * solution;
            }
            return true;
        }

        /**
         * @return D Z, the clique's solution with each row scaled by its sigma: the solution itself when the clique's noise model is unit
         */
        const gtsam::Matrix &scaleBySigmas(const gtsam::GaussianConditional &cond, const gtsam::Matrix &solution, gtsam::Matrix &scaledSolution) {
            const auto &model = cond.get_model();
            if (!model || model->isUnit())
                return solution;
            scaledSolution.noalias() = model->sigmasRef().asDiagonal() * solution;
            return scaledSolution;
        }

        /**
         * A clique of one key with no parent and no child, as a tag that no frame saw yet has, shares nothing with any other key: the key's
         * covariance is the clique's own, and its cross covariance with every other key is zero. A clique with a child is not one, since
         * the child's keys depend on its key.
         *
         * @return the index in keys of such a clique's key, or nothing if the clique is not such a clique or keys has its key twice
         */
        std::optional<size_t> findIsolatedKeyIndex(const gtsam::ISAM2Clique &clique, const gtsam::KeyVector &keys) {
            const auto &cond = clique.conditional();
            if (cond->nrFrontals() != 1 || cond->nrParents() != 0 || !clique.children.empty())
                return std::nullopt;
            const gtsam::Key key = *cond->beginFrontals();
            if (std::count(keys.begin(), keys.end(), key) != 1)
                return std::nullopt;
            return static_cast<size_t>(std::find(keys.begin(), keys.end(), key) - keys.begin());
        }

        /**
         * @return the covariance of the one key of a clique that {@link findIsolatedKeyIndex} found
         */
        gtsam::Matrix calculateIsolatedKeyCovariance(const gtsam::GaussianConditional &cond, Eigen::Index dim) {
            gtsam::Matrix z = gtsam::Matrix::Identity(dim, dim);
            cond.R().transpose().triangularView<Eigen::Lower>().solveInPlace(z);
            const auto &model = cond.get_model();
            if (model && !model->isUnit())
                z = model->sigmasRef().asDiagonal() * z;
            return z.transpose() * z;
        }

        /**
         * Sets each key's dimension and its first column among the queried dimensions.
         *
         * @return the total of the dimensions, or nothing if a key is not in the tree
         */
        std::optional<Eigen::Index> calculateKeyColumns(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys, std::vector<Eigen::Index> &dims,
                                                        std::vector<Eigen::Index> &offsets) {
            dims.resize(keys.size());
            offsets.resize(keys.size());
            Eigen::Index totalDim = 0;
            for (size_t i = 0; i < keys.size(); i++) {
                const Eigen::Index d = getKeyDimension(isam, keys[i]);
                if (d <= 0)
                    return std::nullopt;
                dims[i] = d;
                offsets[i] = totalDim;
                totalDim += d;
            }
            return totalDim;
        }

        /**
         * @return E's rows by key: for each queried key, the identity in the key's own columns
         */
        std::unordered_map<gtsam::Key, gtsam::Matrix> createRhsByKey(const gtsam::KeyVector &keys, const std::vector<Eigen::Index> &dims,
                                                                     const std::vector<Eigen::Index> &offsets, Eigen::Index totalDim,
                                                                     size_t cliqueCount) {
            std::unordered_map<gtsam::Key, gtsam::Matrix> rhsByKey;
            rhsByKey.reserve(cliqueCount * 4);
            for (size_t i = 0; i < keys.size(); i++) {
                auto [entry, inserted] = rhsByKey.try_emplace(keys[i], gtsam::Matrix::Zero(dims[i], totalDim));
                entry->second.middleCols(offsets[i], dims[i]).setIdentity();
            }
            return rhsByKey;
        }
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
        for (const gtsam::ISAM2Clique *cur = nodeIt->second.get(); cur != nullptr; cur = cur->parent().get()) {
            const auto &cond = cur->conditional();
            if (!cond || (cond->get_model() && cond->get_model()->isConstrained()))
                return std::nullopt;
            chain.push_back(cur);
        }

        std::unordered_map<gtsam::Key, gtsam::Matrix> rhsByKey;
        rhsByKey.reserve(chain.size() * 4);
        rhsByKey.emplace(key, gtsam::Matrix::Identity(keyDim, keyDim));

        gtsam::Matrix covariance = gtsam::Matrix::Zero(keyDim, keyDim);
        gtsam::Matrix rhsFrontal;
        gtsam::Matrix scaledZ;

        for (const gtsam::ISAM2Clique *clique : chain) {
            const auto &cond = clique->conditional();
            if (cond->R().rows() != cond->R().cols())
                return std::nullopt;
            if (!solveClique(*cond, keyDim, rhsByKey, rhsFrontal))
                continue;

            // Accumulate Sigma += (D * Z)^T * (D * Z).
            const gtsam::Matrix &z = scaleBySigmas(*cond, rhsFrontal, scaledZ);
            covariance.noalias() += z.transpose() * z;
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

        std::vector<Eigen::Index> dims, offsets;
        const std::optional<Eigen::Index> totalDim = calculateKeyColumns(isam, keys, dims, offsets);
        if (!totalDim.has_value())
            return std::nullopt;

        std::unordered_map<gtsam::Key, gtsam::Matrix> rhsByKey = createRhsByKey(keys, dims, offsets, *totalDim, orderedCliques.size());
        gtsam::Matrix covariance = gtsam::Matrix::Zero(*totalDim, *totalDim);
        gtsam::Matrix rhsFrontal;
        gtsam::Matrix scaledZ;

        for (const CliqueInfo &info : orderedCliques) {
            const auto &cond = info.clique->conditional();
            if (cond->R().rows() != cond->R().cols())
                return std::nullopt;

            // An isolated key needs only its own block, not a solve as wide as every queried dimension.
            if (const std::optional<size_t> i = findIsolatedKeyIndex(*info.clique, keys)) {
                covariance.block(offsets[*i], offsets[*i], dims[*i], dims[*i]) = calculateIsolatedKeyCovariance(*cond, dims[*i]);
                rhsByKey.erase(keys[*i]);
                continue;
            }
            if (!solveClique(*cond, *totalDim, rhsByKey, rhsFrontal))
                continue;

            const gtsam::Matrix &z = scaleBySigmas(*cond, rhsFrontal, scaledZ);
            covariance.noalias() += z.transpose() * z;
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

        std::vector<Eigen::Index> dims, offsets;
        const std::optional<Eigen::Index> totalDim = calculateKeyColumns(isam, keys, dims, offsets);
        if (!totalDim.has_value())
            return false;

        std::unordered_map<gtsam::Key, gtsam::Matrix> rhsByKey = createRhsByKey(keys, dims, offsets, *totalDim, orderedCliques.size());
        std::vector<gtsam::Matrix> diagCovs(keys.size());
        for (size_t i = 0; i < keys.size(); i++)
            diagCovs[i] = gtsam::Matrix::Zero(dims[i], dims[i]);

        gtsam::Matrix rhsFrontal;
        gtsam::Matrix scaledZ;

        for (const CliqueInfo &info : orderedCliques) {
            const auto &cond = info.clique->conditional();
            if (cond->R().rows() != cond->R().cols())
                return false;

            if (const std::optional<size_t> i = findIsolatedKeyIndex(*info.clique, keys)) {
                diagCovs[*i] = calculateIsolatedKeyCovariance(*cond, dims[*i]);
                rhsByKey.erase(keys[*i]);
                continue;
            }
            if (!solveClique(*cond, *totalDim, rhsByKey, rhsFrontal))
                continue;

            const gtsam::Matrix &z = scaleBySigmas(*cond, rhsFrontal, scaledZ);
            for (size_t i = 0; i < keys.size(); i++) {
                const auto slice = z.middleCols(offsets[i], dims[i]);
                diagCovs[i].noalias() += slice.transpose() * slice;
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
