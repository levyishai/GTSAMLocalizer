#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/inference/Key.h>
#include <gtsam/nonlinear/ISAM2.h>

#include <map>
#include <optional>

namespace gtsamlocalizer {
    /**
     * Exact marginal and joint covariance extraction directly from iSAM2's Bayes tree conditionals, without re-eliminating the
     * ancestor cliques with QR.
     * <p>
     * On the union of ancestor paths from the queried keys to the roots, the stacked square-root information matrix R is already
     * upper triangular (leaves before parents). Solving R^T Z = E_Q bottom-up by clique gives the exact covariance
     * Sigma_QQ = sum_c (D_c Z_c)^T (D_c Z_c), where D_c is the conditional's diagonal noise model (identity when unit).
     */
    namespace BayesTreeCovariance {
        /**
         * @return the exact marginal covariance of one key, or std::nullopt if the tree structure requires fallback
         */
        std::optional<gtsam::Matrix> calculateSingleKeyCovariance(const gtsam::ISAM2 &isam, gtsam::Key key);

        /**
         * @return the exact joint marginal covariance of the given keys in their given order, or std::nullopt on fallback
         */
        std::optional<gtsam::Matrix> calculateJointCovariance(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys);

        /**
         * Computes each key's individual diagonal marginal covariance block in a single bottom-up pass (avoiding off-diagonal
         * cross-products).
         *
         * @return true on success, false if the caller should fall back to jointMarginalCovariance
         */
        bool calculateMarginalCovariances(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys,
                                          std::map<gtsam::Key, gtsam::Matrix> &covariances);
    }
}
