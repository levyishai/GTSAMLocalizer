#include "gtsamlocalizer/ChiSquare.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace gtsamlocalizer {
    double ChiSquare::calculateQuantile(double probability, int degreesOfFreedom) {
        const double k = degreesOfFreedom;
        const double z = calculateStandardNormalQuantile(probability);
        const double term = 1 - 2 / (9 * k) + z * std::sqrt(2 / (9 * k));
        return k * std::max(term, 0.0) * std::max(term, 0.0) * std::max(term, 0.0);
    }

    double ChiSquare::calculateStandardNormalQuantile(double probability) {
        static const double A[] = {-3.969683028665376e+01, 2.209460984245205e+02, -2.759285104469687e+02,
                                   1.383577518672690e+02, -3.066479806614716e+01, 2.506628277459239e+00};
        static const double B[] = {-5.447609879822406e+01, 1.615858368580409e+02, -1.556989798598866e+02,
                                   6.680131188771972e+01, -1.328068155288572e+01};
        static const double C[] = {-7.784894002430293e-03, -3.223964580411365e-01, -2.400758277161838e+00,
                                   -2.549732539343734e+00, 4.374664141464968e+00, 2.938163982698783e+00};
        static const double D[] = {7.784695709041462e-03, 3.224671290700398e-01, 2.445134137142996e+00,
                                   3.754408661907416e+00};
        const double lowTail = 0.02425;

        if (probability < lowTail) {
            const double q = std::sqrt(-2 * std::log(probability));
            return (((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5]) /
                   ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1);
        }
        if (probability > 1 - lowTail) {
            const double q = std::sqrt(-2 * std::log(1 - probability));
            return -(((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5]) /
                   ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1);
        }

        const double q = probability - 0.5;
        const double r = q * q;
        return (((((A[0] * r + A[1]) * r + A[2]) * r + A[3]) * r + A[4]) * r + A[5]) * q /
               (((((B[0] * r + B[1]) * r + B[2]) * r + B[3]) * r + B[4]) * r + 1);
    }

    namespace {
        double calculateTagOutlierThreshold(double frameGateProbability, size_t tagCount) {
            const double adjustedProbability = std::min(1.0 - (1.0 - frameGateProbability) / static_cast<double>(tagCount), 1.0 - 1e-15);
            return ChiSquare::calculateQuantile(adjustedProbability, 8);
        }

        double calculateDenseSubsetChiSquare(const Eigen::MatrixXd &innovationCovariance, const Eigen::VectorXd &residuals,
                                             const std::vector<size_t> &indices, Eigen::VectorXd *subResidualsOut = nullptr,
                                             Eigen::LDLT<Eigen::MatrixXd> *ldltOut = nullptr) {
            const Eigen::Index dim = static_cast<Eigen::Index>(indices.size()) * 8;
            Eigen::MatrixXd subCovariance(dim, dim);
            Eigen::VectorXd subResiduals(dim);
            for (size_t i = 0; i < indices.size(); i++) {
                const Eigen::Index srcRow = static_cast<Eigen::Index>(indices[i]) * 8;
                const Eigen::Index dstRow = static_cast<Eigen::Index>(i) * 8;
                subResiduals.segment<8>(dstRow) = residuals.segment<8>(srcRow);
                for (size_t j = 0; j < indices.size(); j++) {
                    const Eigen::Index srcCol = static_cast<Eigen::Index>(indices[j]) * 8;
                    const Eigen::Index dstCol = static_cast<Eigen::Index>(j) * 8;
                    subCovariance.block<8, 8>(dstRow, dstCol) = innovationCovariance.block<8, 8>(srcRow, srcCol);
                }
            }
            Eigen::LDLT<Eigen::MatrixXd> ldlt(subCovariance);
            const double statistic = subResiduals.dot(ldlt.solve(subResiduals));
            if (subResidualsOut != nullptr)
                *subResidualsOut = std::move(subResiduals);
            if (ldltOut != nullptr)
                *ldltOut = std::move(ldlt);
            return statistic < 0.0 ? 0.0 : statistic;
        }
    }

    template<int N>
    std::optional<ChiSquare::IsolatedTagSubset> ChiSquare::isolateWoodburyInliers(const std::vector<WoodburyTagStats<N>> &tagStats,
                                                                                  const Eigen::Matrix<double, N, N> &covariance,
                                                                                  double pixelStandardDeviation, double frameGateProbability,
                                                                                  double wholeFrameChiSquare) {
        const size_t tagCount = tagStats.size();
        if (tagCount < 2)
            return std::nullopt;
        const double tagOutlierThreshold = calculateTagOutlierThreshold(frameGateProbability, tagCount);

        std::vector<size_t> active(tagCount);
        for (size_t i = 0; i < tagCount; i++)
            active[i] = i;
        std::vector<size_t> dropped;
        dropped.reserve(tagCount - 1);

        const auto sumStats = [&](const std::vector<size_t> &indices) {
            WoodburyTagStats<N> sum;
            for (const size_t index : indices) {
                sum.GtG.noalias() += tagStats[index].GtG;
                sum.Gtr.noalias() += tagStats[index].Gtr;
                sum.squaredError += tagStats[index].squaredError;
            }
            return sum;
        };
        const auto evaluateStats = [&](const WoodburyTagStats<N> &stats) {
            return calculateWoodburyStatistic<N>(stats.GtG, stats.Gtr, stats.squaredError, covariance, pixelStandardDeviation);
        };

        WoodburyTagStats<N> activeSum = sumStats(active);
        while (active.size() >= 2) {
            size_t bestPosition = active.size();
            double bestChiSquare = std::numeric_limits<double>::infinity();
            for (size_t pos = 0; pos < active.size(); pos++) {
                const WoodburyTagStats<N> &candidate = tagStats[active[pos]];
                const Eigen::Matrix<double, N, N> reducedGtG = activeSum.GtG - candidate.GtG;
                const Eigen::Matrix<double, N, 1> reducedGtr = activeSum.Gtr - candidate.Gtr;
                const double rawReducedSqError = activeSum.squaredError - candidate.squaredError;
                const double reducedSqError = rawReducedSqError < 0.0 ? 0.0 : rawReducedSqError;
                const double chiSquare = calculateWoodburyStatistic<N>(reducedGtG, reducedGtr, reducedSqError,
                                                                       covariance, pixelStandardDeviation);
                if (std::isfinite(chiSquare) && chiSquare < bestChiSquare) {
                    bestChiSquare = chiSquare;
                    bestPosition = pos;
                }
            }
            if (bestPosition == active.size())
                return std::nullopt;

            dropped.push_back(active[bestPosition]);
            active.erase(active.begin() + static_cast<std::ptrdiff_t>(bestPosition));
            activeSum = sumStats(active);
            const double subsetChiSquare = evaluateStats(activeSum);
            const double subsetThreshold = calculateQuantile(frameGateProbability, static_cast<int>(active.size()) * 8);
            if (!std::isfinite(subsetChiSquare) || !(subsetChiSquare <= subsetThreshold))
                continue;

            for (const size_t droppedIndex : dropped) {
                double withDroppedChiSquare = wholeFrameChiSquare;
                if (dropped.size() > 1) {
                    WoodburyTagStats<N> withDropped = activeSum;
                    withDropped.GtG.noalias() += tagStats[droppedIndex].GtG;
                    withDropped.Gtr.noalias() += tagStats[droppedIndex].Gtr;
                    withDropped.squaredError += tagStats[droppedIndex].squaredError;
                    withDroppedChiSquare = evaluateStats(withDropped);
                }
                if (!std::isfinite(withDroppedChiSquare) || !(withDroppedChiSquare - subsetChiSquare > tagOutlierThreshold))
                    return std::nullopt;
            }
            if (active.size() == 1) {
                for (const size_t droppedIndex : dropped) {
                    const double soloChiSquare = evaluateStats(tagStats[droppedIndex]);
                    if (!std::isfinite(soloChiSquare) || !(soloChiSquare > tagOutlierThreshold))
                        return std::nullopt;
                }
            }
            if (dropped.size() >= 2) {
                const double droppedChiSquare = evaluateStats(sumStats(dropped));
                const double droppedThreshold = calculateQuantile(frameGateProbability, static_cast<int>(dropped.size()) * 8);
                if (!std::isfinite(droppedChiSquare) || !(droppedChiSquare > droppedThreshold))
                    return std::nullopt;
            }
            return IsolatedTagSubset{std::move(active), subsetChiSquare, subsetThreshold, activeSum.squaredError};
        }
        return std::nullopt;
    }

    template std::optional<ChiSquare::IsolatedTagSubset> ChiSquare::isolateWoodburyInliers<6>(
            const std::vector<WoodburyTagStats<6>> &, const Eigen::Matrix<double, 6, 6> &, double, double, double);
    template std::optional<ChiSquare::IsolatedTagSubset> ChiSquare::isolateWoodburyInliers<7>(
            const std::vector<WoodburyTagStats<7>> &, const Eigen::Matrix<double, 7, 7> &, double, double, double);

    std::optional<ChiSquare::IsolatedTagSubset> ChiSquare::isolateDenseInliers(const Eigen::MatrixXd &innovationCovariance,
                                                                               const Eigen::VectorXd &residuals,
                                                                               const double *tagSquaredErrors, size_t tagCount,
                                                                               double frameGateProbability, double wholeFrameChiSquare,
                                                                               const Eigen::LDLT<Eigen::MatrixXd> &wholeFrameLdlt) {
        if (tagCount < 2)
            return std::nullopt;
        const double tagOutlierThreshold = calculateTagOutlierThreshold(frameGateProbability, tagCount);

        std::vector<size_t> active(tagCount);
        for (size_t i = 0; i < tagCount; i++)
            active[i] = i;
        std::vector<size_t> dropped;
        dropped.reserve(tagCount - 1);

        Eigen::VectorXd currentResiduals = residuals;
        Eigen::LDLT<Eigen::MatrixXd> currentLdlt = wholeFrameLdlt;

        while (active.size() >= 2) {
            const Eigen::Index dim = static_cast<Eigen::Index>(active.size()) * 8;
            const Eigen::VectorXd y = currentLdlt.solve(currentResiduals);
            const Eigen::MatrixXd inverse = currentLdlt.solve(Eigen::MatrixXd::Identity(dim, dim));
            if (!y.allFinite() || !inverse.allFinite())
                return std::nullopt;

            size_t bestPosition = active.size();
            double bestDrop = -std::numeric_limits<double>::infinity();
            for (size_t pos = 0; pos < active.size(); pos++) {
                const Eigen::Index offset = static_cast<Eigen::Index>(pos) * 8;
                const Eigen::VectorXd yBlock = y.segment(offset, 8);
                const Eigen::MatrixXd wBlock = inverse.block(offset, offset, 8, 8);
                const double drop = yBlock.dot(wBlock.ldlt().solve(yBlock));
                if (std::isfinite(drop) && drop > bestDrop) {
                    bestDrop = drop;
                    bestPosition = pos;
                }
            }
            if (bestPosition == active.size())
                return std::nullopt;

            dropped.push_back(active[bestPosition]);
            active.erase(active.begin() + static_cast<std::ptrdiff_t>(bestPosition));

            const double subsetChiSquare = calculateDenseSubsetChiSquare(innovationCovariance, residuals, active,
                                                                         &currentResiduals, &currentLdlt);
            const double subsetThreshold = calculateQuantile(frameGateProbability, static_cast<int>(active.size()) * 8);
            if (!std::isfinite(subsetChiSquare) || !(subsetChiSquare <= subsetThreshold))
                continue;

            for (const size_t droppedIndex : dropped) {
                double withDroppedChiSquare = wholeFrameChiSquare;
                if (dropped.size() > 1) {
                    std::vector<size_t> withDropped = active;
                    withDropped.push_back(droppedIndex);
                    withDroppedChiSquare = calculateDenseSubsetChiSquare(innovationCovariance, residuals, withDropped);
                }
                if (!std::isfinite(withDroppedChiSquare) || !(withDroppedChiSquare - subsetChiSquare > tagOutlierThreshold))
                    return std::nullopt;
            }
            if (active.size() == 1) {
                for (const size_t droppedIndex : dropped) {
                    const Eigen::Index offset = static_cast<Eigen::Index>(droppedIndex) * 8;
                    const Eigen::VectorXd rBlock = residuals.segment(offset, 8);
                    const Eigen::MatrixXd sBlock = innovationCovariance.block(offset, offset, 8, 8);
                    const double soloChiSquare = rBlock.dot(sBlock.ldlt().solve(rBlock));
                    if (!std::isfinite(soloChiSquare) || !(soloChiSquare > tagOutlierThreshold))
                        return std::nullopt;
                }
            }
            if (dropped.size() >= 2) {
                const double droppedChiSquare = calculateDenseSubsetChiSquare(innovationCovariance, residuals, dropped);
                const double droppedThreshold = calculateQuantile(frameGateProbability, static_cast<int>(dropped.size()) * 8);
                if (!std::isfinite(droppedChiSquare) || !(droppedChiSquare > droppedThreshold))
                    return std::nullopt;
            }

            double keptSqError = 0.0;
            for (const size_t index : active)
                keptSqError += tagSquaredErrors[index];
            return IsolatedTagSubset{std::move(active), subsetChiSquare, subsetThreshold, keptSqError};
        }
        return std::nullopt;
    }
}
