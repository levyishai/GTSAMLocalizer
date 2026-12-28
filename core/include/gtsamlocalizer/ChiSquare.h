/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/LU>

#include <algorithm>

namespace gtsamlocalizer {
    /**
     * The frame gate's chi-square arithmetic: the quantile that is its threshold, and its statistic by the Woodbury identity.
     */
    class ChiSquare {
    public:
        /**
         * Approximates the chi-square quantile with the Wilson-Hilferty transformation, which is accurate to a few percent
         * for the degrees of freedom a frame has (8 per tag) and needs no statistics library.
         *
         * @param probability      the probability, between 0 and 1, exclusive
         * @param degreesOfFreedom the degrees of freedom, at least 1
         * @return the value below which a chi-square variable falls with the given probability
         */
        static double calculateQuantile(double probability, int degreesOfFreedom);

        /**
         * @param probability the probability, between 0 and 1, exclusive
         * @return the standard normal quantile, from Acklam's rational approximation (relative error below 1.2e-9)
         */
        static double calculateStandardNormalQuantile(double probability);

        /**
         * The gate's statistic r^T S^-1 r of a frame, with S = G C G^T + sigma^2 I, for N uncertain inputs: the robot pose (6), and the
         * frame's capture time (a seventh) when the camera's timestamps are uncertain.
         * <p>
         * The Woodbury identity gives it from the N by N covariance C instead of the frame's S, at a fixed size, so no frame of a fixed
         * map is gated with the heap:
         * r^T S^-1 r = (r^T r - w^T (I + L^T G^T G L / sigma^2)^-1 w / sigma^2) / sigma^2, with C = L L^T and w = L^T G^T r.
         *
         * @param GtG                    the sum over the frame's pixel values of G^T G, with G the derivative of the pixels by the inputs
         * @param Gtr                    the sum of G^T r, with r the residuals
         * @param squaredResidualSum     r^T r
         * @param covariance             the inputs' covariance, C
         * @param pixelStandardDeviation sigma
         * @return r^T S^-1 r. It is a difference of two numbers that are close when the residuals lie in G's span and C is large, so
         * rounding could take it slightly below zero, which the exact value never is; it is returned as zero then
         */
        template<int N>
        static double calculateWoodburyStatistic(const Eigen::Matrix<double, N, N> &GtG, const Eigen::Matrix<double, N, 1> &Gtr,
                                                 double squaredResidualSum, const Eigen::Matrix<double, N, N> &covariance,
                                                 double pixelStandardDeviation) {
            using Matrix = Eigen::Matrix<double, N, N>;
            using Vector = Eigen::Matrix<double, N, 1>;
            const double invPixelVariance = 1.0 / (pixelStandardDeviation * pixelStandardDeviation);
            const Eigen::LLT<Matrix> covLlt(covariance);
            if (covLlt.info() == Eigen::Success) {
                const Matrix L = covLlt.matrixL();
                Matrix M = Matrix::Identity();
                M.noalias() += invPixelVariance * ((L.transpose() * GtG) * L);
                const Vector w = L.transpose() * Gtr;
                return std::max(0.0, invPixelVariance * (squaredResidualSum - invPixelVariance * w.dot(M.llt().solve(w))));
            }
            // A covariance that is not positive definite has no Cholesky factor, so the identity is solved in its form without one,
            // (I + C G^T G / sigma^2) y = C G^T r, by LU, which needs no symmetry or definiteness.
            const Matrix A = Matrix::Identity() + invPixelVariance * (covariance * GtG);
            const Vector y = A.lu().solve(covariance * Gtr);
            return std::max(0.0, invPixelVariance * (squaredResidualSum - invPixelVariance * Gtr.dot(y)));
        }
    };
}
