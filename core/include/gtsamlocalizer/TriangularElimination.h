#pragma once

#include <gtsam/inference/Ordering.h>
#include <gtsam/linear/GaussianFactorGraph.h>

#include <optional>

namespace gtsamlocalizer {
    /**
     * The dense elimination iSAM2 runs on each clique of the smoother: GTSAM's QR elimination, with a shortcut for a clique that takes
     * over a large triangular factor.
     * <p>
     * When iSAM2 eliminates a clique it stacks the clique's factors into one matrix and makes it upper triangular with a QR
     * factorization. One of those factors is usually what the clique below passed up, which is upper triangular already. While tags
     * or cameras are estimated that factor holds every estimated quantity, a few hundred columns, and the factorization redoes all of
     * it for the few rows the clique adds, at every update. Here the triangle is kept as it is: the columns that are not in it are
     * factorized on their own, and the rows that remain are folded into the triangle with Householder reflections, which costs in
     * proportion to those rows instead of the whole matrix. The result is the same factorization up to rounding and the sign of each
     * row, so the estimates are the same up to rounding.
     * <p>
     * For the triangle to be reusable by the clique above, the factor a clique passes up lists the poses first: the next pose is the
     * one the clique above eliminates, and it must come before the triangle's columns, not after them as the order of the keys would
     * put it. GTSAM's own elimination orders the keys it does not eliminate by key, so a clique that passes up a large factor is
     * eliminated here in that other order. A small clique, and every clique of a graph of poses alone, as with a fixed map, goes
     * through GTSAM's elimination unchanged.
     * <p>
     * In a clique that eliminates quantities which are in the triangle, those come out in the triangle's order, after the poses,
     * instead of the order iSAM2 asked for. Any order inside a clique is a valid one. iSAM2 only relies on it when it removes
     * variables from a clique, where they must be the clique's first; the smoother removes poses alone
     * ({@link OrderedFixedLagSmoother::POSE_SYMBOL}), and the poses keep the order asked for. A request in which a pose follows
     * another variable is not reordered.
     */
    namespace TriangularElimination {
        /**
         * Eliminates the frontal keys from the factors, as gtsam::EliminateQR does.
         *
         * @return the conditional of the frontal keys given the others, and the factor that remains on the others
         */
        gtsam::GaussianFactorGraph::EliminationResult eliminate(const gtsam::GaussianFactorGraph &factors, const gtsam::Ordering &frontalKeys);

        namespace detail {
            /**
             * The shortcut alone, for the tests. It needs the factor with the most rows to be square, upper triangular, with unit
             * noise and at least 24 rows of which 24 can stay as they are, the other factors to bring at least as many rows as there
             * are columns outside the triangle, and every factor to be a Jacobian factor without a constrained noise model.
             *
             * @return the elimination's result, or nothing when the shortcut does not apply
             */
            std::optional<gtsam::GaussianFactorGraph::EliminationResult> eliminateOntoTriangularFactor(const gtsam::GaussianFactorGraph &factors,
                                                                                                         const gtsam::Ordering &frontalKeys);
        }
    }
}
