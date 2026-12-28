/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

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
         * @return the marginal covariance of one key
         */
        gtsam::Matrix calculateMarginalCovariance(const gtsam::ISAM2 &isam, gtsam::Key key);

        /**
         * @return the joint marginal covariance of the keys, with the blocks in the keys' given order
         */
        gtsam::Matrix calculateJointCovariance(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys);

        /**
         * Calculates each key's own marginal covariance in one pass over the tree, without the blocks between the keys.
         *
         * @return the marginal covariance of every key
         */
        std::map<gtsam::Key, gtsam::Matrix> calculateMarginalCovariances(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys);

        /**
         * The calculations on the tree alone, which the functions above try first. They give nothing when the tree cannot be read this
         * way: a key that is not in it, a constrained noise model or a conditional that is not square on the way to the root, or a result
         * that is not finite. The functions above then return GTSAM's own marginals, which re-eliminate and give the same covariance.
         * They are declared for the tests that compare them with GTSAM's.
         */
        namespace detail {
            /**
             * @return the marginal covariance of one key, or nothing when the tree cannot be read this way
             */
            std::optional<gtsam::Matrix> calculateSingleKeyCovariance(const gtsam::ISAM2 &isam, gtsam::Key key);

            /**
             * @return the joint marginal covariance of the keys in their given order, or nothing when the tree cannot be read this way
             */
            std::optional<gtsam::Matrix> calculateJointCovariance(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys);

            /**
             * @param covariances gets every key's marginal covariance; when the function returns false, it may hold some of the keys
             * @return false when the tree cannot be read this way
             */
            bool calculateMarginalCovariances(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys,
                                              std::map<gtsam::Key, gtsam::Matrix> &covariances);
        }
    }
}
