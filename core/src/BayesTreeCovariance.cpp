#include "gtsamlocalizer/BayesTreeCovariance.h"

#include <gtsam/linear/GaussianConditional.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2Clique.h>

#include <algorithm>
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
    }

    std::optional<gtsam::Matrix> calculateSingleKeyCovariance(const gtsam::ISAM2 &isam, gtsam::Key key) {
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
            const Eigen::Index frontalDim = cond->R().cols();
            if (cond->R().rows() != frontalDim)
                return std::nullopt;

            rhsFrontal.setZero(frontalDim, keyDim);
            bool hasNonZero = false;
            Eigen::Index rowOffset = 0;
            for (auto it = cond->beginFrontals(); it != cond->endFrontals(); ++it) {
                const Eigen::Index dim = static_cast<Eigen::Index>(cond->getDim(it));
                const auto rhsIt = rhsByKey.find(*it);
                if (rhsIt != rhsByKey.end()) {
                    rhsFrontal.middleRows(rowOffset, dim) = rhsIt->second;
                    rhsByKey.erase(rhsIt);
                    hasNonZero = true;
                }
                rowOffset += dim;
            }
            if (!hasNonZero)
                continue;

            // Solve R^T * Z = rhsFrontal in place.
            cond->R().transpose().triangularView<Eigen::Lower>().solveInPlace(rhsFrontal);

            // Propagate to parents: rhs[p] -= S_p^T * Z.
            for (auto it = cond->beginParents(); it != cond->endParents(); ++it) {
                const Eigen::Index pDim = static_cast<Eigen::Index>(cond->getDim(it));
                auto [entry, inserted] = rhsByKey.try_emplace(*it);
                if (inserted) {
                    entry->second.noalias() = -(cond->S(it).transpose() * rhsFrontal);
                } else {
                    entry->second.noalias() -= cond->S(it).transpose() * rhsFrontal;
                }
                (void)pDim;
            }

            // Accumulate Sigma += (D * Z)^T * (D * Z).
            const auto &model = cond->get_model();
            if (model && !model->isUnit()) {
                scaledZ.noalias() = model->sigmasRef().asDiagonal() * rhsFrontal;
                covariance.noalias() += scaledZ.transpose() * scaledZ;
            } else {
                covariance.noalias() += rhsFrontal.transpose() * rhsFrontal;
            }
        }

        if (!covariance.allFinite())
            return std::nullopt;
        return 0.5 * (covariance + covariance.transpose());
    }

    std::optional<gtsam::Matrix> calculateJointCovariance(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys) {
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

        // Track active columns per key to avoid dense zero work on disconnected subtrees (e.g. unseen tags).
        std::unordered_map<gtsam::Key, gtsam::Matrix> rhsByKey;
        rhsByKey.reserve(orderedCliques.size() * 4);
        for (size_t i = 0; i < keys.size(); i++) {
            auto [entry, inserted] = rhsByKey.try_emplace(keys[i], gtsam::Matrix::Zero(dims[i], totalDim));
            entry->second.middleCols(offsets[i], dims[i]).setIdentity();
        }

        gtsam::Matrix covariance = gtsam::Matrix::Zero(totalDim, totalDim);
        gtsam::Matrix rhsFrontal;
        gtsam::Matrix scaledZ;

        for (const CliqueInfo &info : orderedCliques) {
            const auto &cond = info.clique->conditional();
            const Eigen::Index frontalDim = cond->R().cols();
            if (cond->R().rows() != frontalDim)
                return std::nullopt;

            // Fast path: disconnected root clique containing a single queried key (e.g. unseen tag).
            if (cond->nrFrontals() == 1 && cond->nrParents() == 0) {
                const gtsam::Key k = *cond->beginFrontals();
                const auto rhsIt = rhsByKey.find(k);
                if (rhsIt == rhsByKey.end())
                    continue;
                // Find the unique query index matching k (if duplicated keys exist, fall through to general path).
                size_t matchCount = 0, matchIdx = 0;
                for (size_t i = 0; i < keys.size(); i++) {
                    if (keys[i] == k) {
                        matchCount++;
                        matchIdx = i;
                    }
                }
                if (matchCount == 1) {
                    const Eigen::Index d = dims[matchIdx];
                    gtsam::Matrix z = gtsam::Matrix::Identity(d, d);
                    cond->R().transpose().triangularView<Eigen::Lower>().solveInPlace(z);
                    const auto &model = cond->get_model();
                    if (model && !model->isUnit())
                        z = model->sigmasRef().asDiagonal() * z;
                    covariance.block(offsets[matchIdx], offsets[matchIdx], d, d).noalias() += z.transpose() * z;
                    rhsByKey.erase(rhsIt);
                    continue;
                }
            }

            rhsFrontal.setZero(frontalDim, totalDim);
            bool hasNonZero = false;
            Eigen::Index rowOffset = 0;
            for (auto it = cond->beginFrontals(); it != cond->endFrontals(); ++it) {
                const Eigen::Index dim = static_cast<Eigen::Index>(cond->getDim(it));
                const auto rhsIt = rhsByKey.find(*it);
                if (rhsIt != rhsByKey.end()) {
                    rhsFrontal.middleRows(rowOffset, dim) = rhsIt->second;
                    rhsByKey.erase(rhsIt);
                    hasNonZero = true;
                }
                rowOffset += dim;
            }
            if (!hasNonZero)
                continue;

            cond->R().transpose().triangularView<Eigen::Lower>().solveInPlace(rhsFrontal);

            for (auto it = cond->beginParents(); it != cond->endParents(); ++it) {
                auto [entry, inserted] = rhsByKey.try_emplace(*it);
                if (inserted)
                    entry->second.noalias() = -(cond->S(it).transpose() * rhsFrontal);
                else
                    entry->second.noalias() -= cond->S(it).transpose() * rhsFrontal;
            }

            const auto &model = cond->get_model();
            if (model && !model->isUnit()) {
                scaledZ.noalias() = model->sigmasRef().asDiagonal() * rhsFrontal;
                covariance.noalias() += scaledZ.transpose() * scaledZ;
            } else {
                covariance.noalias() += rhsFrontal.transpose() * rhsFrontal;
            }
        }

        if (!covariance.allFinite())
            return std::nullopt;
        return 0.5 * (covariance + covariance.transpose());
    }

    bool calculateMarginalCovariances(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys,
                                      std::map<gtsam::Key, gtsam::Matrix> &covariances) {
        if (keys.empty())
            return true;

        std::vector<CliqueInfo> orderedCliques;
        if (!collectAncestorCliquesBottomUp(isam, keys, orderedCliques))
            return false;

        std::vector<Eigen::Index> dims(keys.size());
        std::vector<Eigen::Index> offsets(keys.size());
        Eigen::Index totalDim = 0;
        for (size_t i = 0; i < keys.size(); i++) {
            const Eigen::Index d = getKeyDimension(isam, keys[i]);
            if (d <= 0)
                return false;
            dims[i] = d;
            offsets[i] = totalDim;
            totalDim += d;
        }

        std::unordered_map<gtsam::Key, gtsam::Matrix> rhsByKey;
        rhsByKey.reserve(orderedCliques.size() * 4);
        std::vector<gtsam::Matrix> diagCovs(keys.size());
        for (size_t i = 0; i < keys.size(); i++) {
            diagCovs[i] = gtsam::Matrix::Zero(dims[i], dims[i]);
            auto [entry, inserted] = rhsByKey.try_emplace(keys[i], gtsam::Matrix::Zero(dims[i], totalDim));
            entry->second.middleCols(offsets[i], dims[i]).setIdentity();
        }

        gtsam::Matrix rhsFrontal;
        gtsam::Matrix scaledZ;

        for (const CliqueInfo &info : orderedCliques) {
            const auto &cond = info.clique->conditional();
            const Eigen::Index frontalDim = cond->R().cols();
            if (cond->R().rows() != frontalDim)
                return false;

            if (cond->nrFrontals() == 1 && cond->nrParents() == 0) {
                const gtsam::Key k = *cond->beginFrontals();
                const auto rhsIt = rhsByKey.find(k);
                if (rhsIt == rhsByKey.end())
                    continue;
                size_t matchCount = 0, matchIdx = 0;
                for (size_t i = 0; i < keys.size(); i++) {
                    if (keys[i] == k) {
                        matchCount++;
                        matchIdx = i;
                    }
                }
                if (matchCount == 1) {
                    const Eigen::Index d = dims[matchIdx];
                    gtsam::Matrix z = gtsam::Matrix::Identity(d, d);
                    cond->R().transpose().triangularView<Eigen::Lower>().solveInPlace(z);
                    const auto &model = cond->get_model();
                    if (model && !model->isUnit())
                        z = model->sigmasRef().asDiagonal() * z;
                    diagCovs[matchIdx].noalias() += z.transpose() * z;
                    rhsByKey.erase(rhsIt);
                    continue;
                }
            }

            rhsFrontal.setZero(frontalDim, totalDim);
            bool hasNonZero = false;
            Eigen::Index rowOffset = 0;
            for (auto it = cond->beginFrontals(); it != cond->endFrontals(); ++it) {
                const Eigen::Index dim = static_cast<Eigen::Index>(cond->getDim(it));
                const auto rhsIt = rhsByKey.find(*it);
                if (rhsIt != rhsByKey.end()) {
                    rhsFrontal.middleRows(rowOffset, dim) = rhsIt->second;
                    rhsByKey.erase(rhsIt);
                    hasNonZero = true;
                }
                rowOffset += dim;
            }
            if (!hasNonZero)
                continue;

            cond->R().transpose().triangularView<Eigen::Lower>().solveInPlace(rhsFrontal);

            for (auto it = cond->beginParents(); it != cond->endParents(); ++it) {
                auto [entry, inserted] = rhsByKey.try_emplace(*it);
                if (inserted)
                    entry->second.noalias() = -(cond->S(it).transpose() * rhsFrontal);
                else
                    entry->second.noalias() -= cond->S(it).transpose() * rhsFrontal;
            }

            const auto &model = cond->get_model();
            const gtsam::Matrix *zPtr = &rhsFrontal;
            if (model && !model->isUnit()) {
                scaledZ.noalias() = model->sigmasRef().asDiagonal() * rhsFrontal;
                zPtr = &scaledZ;
            }
            for (size_t i = 0; i < keys.size(); i++) {
                const auto slice = zPtr->middleCols(offsets[i], dims[i]);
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
}
