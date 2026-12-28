/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "SwerveCalibration.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cstdio>
#include <numeric>
#include <sstream>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        constexpr double DEGREES_PER_RADIAN = 180 / PI;
        constexpr double MILLIMETERS_PER_METER = 1000;
        constexpr double MILLISECONDS_PER_SECOND = 1000;
        /** With fewer modules a window has too little left once its rigid motion is fitted. */
        constexpr size_t MINIMUM_MODULE_COUNT = 3;
        /** What a window's rigid motion takes from its residual: the translation's two coordinates and how far the robot turned. */
        constexpr int RIGID_MOTION_SIZE = 3;
        /** A result needs this many windows, so that each part of the logs has enough to be solved alone. */
        constexpr size_t MINIMUM_WINDOW_COUNT = 80;
        /**
         * The logs are cut into this many blocks of windows. The blocks go to the two parts in turn, so both parts see every kind of
         * driving, and the spread of the values with each block left out in turn is one of the two measures of their uncertainty.
         */
        constexpr size_t BLOCK_COUNT = 8;
        /** A window whose residual is this many standard deviations gets half the weight: beyond it a wheel was slipping. */
        constexpr double HALF_WEIGHT_STANDARD_DEVIATIONS = 3;
        /** The solve is done when weighting the windows again changes no correction by more than this. */
        constexpr double CONVERGED_CORRECTION_CHANGE = 1e-10;
        constexpr int MAXIMUM_ITERATION_COUNT = 200;
        /**
         * The smallest eigenvalue of the windows' summed residuals is what the solution leaves, which is noise. The driving determines
         * the values when every other direction leaves this many times more: under it, the noise picks the direction, as it does for the
         * steering offset all modules share after driving without turning, and for the modules' differences after turning in place.
         */
        constexpr double MINIMUM_DETERMINED_EIGENVALUE_RATIO = 2;
        /** Without noise the smallest eigenvalue is zero but for rounding, and so is an undetermined direction's: this part of the largest. */
        constexpr double ROUNDING_EIGENVALUE_RATIO = 1e-9;
        /** The least determined direction is the steering offset all modules share when it is this close to it, as a cosine. */
        constexpr double MINIMUM_SHARED_OFFSET_DIRECTION_COSINE = 0.9;
        /** Values beyond these are no working drivetrain's, and point at the input: the order of the module locations. */
        constexpr double MAXIMUM_PLAUSIBLE_FACTOR_DIFFERENCE = 0.25;
        constexpr double MAXIMUM_PLAUSIBLE_OFFSET_RADIANS = 0.5;
        /**
         * The module locations are taken as wrong when another layout of them (another order, y negated) leaves less than this part of
         * their residual, as the root of the mean square over all windows. A wrong layout leaves its residual in the windows that turn
         * only, which the median window does not show once the robot turns in under half of them. Slip and noise raise every layout's
         * mean alike.
         */
        constexpr double MAXIMUM_OTHER_LAYOUT_RESIDUAL_RATIO = 0.5;
        /**
         * Of the other layouts, a later one is taken over an earlier one only when it leaves less than this part of its residual. The
         * driving cannot tell a layout from the same layout turned by half a turn, and of two such the first is named, whatever the
         * rounding.
         */
        constexpr double CLEARLY_LOWER_RESIDUAL_RATIO = 0.99;
        /**
         * Up to this many modules, every order of the locations is tried: 24 orders for four modules. With more, every swap of two
         * locations is, since the orders grow with the factorial.
         */
        constexpr size_t MAXIMUM_REORDERED_MODULE_COUNT = 4;
        /**
         * Values that are noise lower the residual of a window they were not fitted on in half the windows at most. A part's values
         * count as lowering the other part's residual when they lower it in more windows than that by this many standard deviations
         * of a count of coin flips. Sensor noise, which differs from window to window, gives that in one part about once in 700 logs.
         * A wheel that slips through a stretch moves many windows of one part together and gives it more often, in that part: both
         * parts have to pass, which a stretch of slip in one of them does not give.
         */
        constexpr double HELD_OUT_STANDARD_DEVIATIONS = 3;
        /**
         * A value this uncertain is not confirmed: it is the size of the errors the calibration is for. A value that changed during the
         * logs, or a wheel that slipped through a stretch of them, shows here too, through the blocks' spread. The spread also holds
         * any difference between the two parts' values (they are alternating blocks: values that differ by some amount between the
         * parts have a spread of at least 0.19 of it), so the parts' values are reported and not compared again.
         */
        constexpr double MAXIMUM_CONFIRMING_FACTOR_STANDARD_DEVIATION = 0.005;
        constexpr double MAXIMUM_CONFIRMING_OFFSET_STANDARD_DEVIATION_RADIANS = 0.5 / DEGREES_PER_RADIAN;
        /** The steering angles are older or newer than the distances when their lag is this many standard deviations from zero... */
        constexpr double CLEAR_LAG_STANDARD_DEVIATIONS = 3;
        /** ...and at least this long. */
        constexpr double MINIMUM_CLEAR_LAG_SECONDS = 0.002;
        /** No steering offset is confirmed when a clear lag moves one of them by more than half of what one may be uncertain by. */
        constexpr double MAXIMUM_LAG_OFFSET_CHANGE_RADIANS = MAXIMUM_CONFIRMING_OFFSET_STANDARD_DEVIATION_RADIANS / 2;
        /** Turning this much more one way than the other is warned about. */
        constexpr double ONE_SIDED_TURNING_RATIO = 4;

        /**
         * The corrections of every module as the solve holds them: per module, its wheel radius factor times the cosine and the sine of
         * its steering offset. A module's corrected displacement is linear in the two.
         */
        using Corrections = Eigen::VectorXd;

        Corrections createCorrections(const Eigen::VectorXd &factors, const Eigen::VectorXd &offsetsRadians) {
            Corrections corrections(2 * factors.size());
            for (Eigen::Index i = 0; i < factors.size(); i++) {
                corrections(2 * i) = factors(i) * std::cos(offsetsRadians(i));
                corrections(2 * i + 1) = factors(i) * std::sin(offsetsRadians(i));
            }
            return corrections;
        }

        /**
         * @return the corrections that leave every module as it is
         */
        Corrections createUnchangedCorrections(Eigen::Index correctionCount) {
            return createCorrections(Eigen::VectorXd::Ones(correctionCount / 2), Eigen::VectorXd::Zero(correctionCount / 2));
        }

        Eigen::VectorXd getFactors(const Corrections &corrections) {
            Eigen::VectorXd factors(corrections.size() / 2);
            for (Eigen::Index i = 0; i < factors.size(); i++)
                factors(i) = std::hypot(corrections(2 * i), corrections(2 * i + 1));
            return factors;
        }

        Eigen::VectorXd getOffsetsRadians(const Corrections &corrections) {
            Eigen::VectorXd offsetsRadians(corrections.size() / 2);
            for (Eigen::Index i = 0; i < offsetsRadians.size(); i++)
                offsetsRadians(i) = std::atan2(corrections(2 * i + 1), corrections(2 * i));
            return offsetsRadians;
        }

        /**
         * @return the values as they are reported: the wheel radius factors, then the steering offsets
         */
        Eigen::VectorXd getValues(const Corrections &corrections) {
            Eigen::VectorXd values(corrections.size());
            values << getFactors(corrections), getOffsetsRadians(corrections);
            return values;
        }

        /**
         * @return the corrections scaled so the wheel radius factors' mean is 1, pointing the way that keeps the modules as they are
         */
        Corrections normalize(const Corrections &corrections) {
            double cosineSum = 0;
            for (Eigen::Index i = 0; i < corrections.size(); i += 2)
                cosineSum += corrections(i);
            return corrections * ((cosineSum < 0 ? -1 : 1) / getFactors(corrections).mean());
        }

        /**
         * @return the modules' displacements over a window as a matrix times the corrections
         */
        Eigen::MatrixXd createDisplacementMatrix(const std::vector<Eigen::Vector2d> &moduleDisplacements) {
            const Eigen::Index moduleCount = static_cast<Eigen::Index>(moduleDisplacements.size());
            Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(2 * moduleCount, 2 * moduleCount);
            for (Eigen::Index i = 0; i < moduleCount; i++) {
                const Eigen::Vector2d &displacement = moduleDisplacements[static_cast<size_t>(i)];
                matrix.block<2, 2>(2 * i, 2 * i) << displacement.x(), -displacement.y(),
                        displacement.y(), displacement.x();
            }
            return matrix;
        }

        /**
         * @return what a rigid motion over a window moves the modules by, as a matrix times the translation and the size of the turn. A
         * robot that turned by an angle moved a module at a location by the location turned by half the angle and a quarter turn more,
         * times twice the sine of half the angle. The direction is taken from the gyro, and the size is left to the fit.
         */
        Eigen::MatrixXd createRigidMotionMatrix(const SwerveMotionWindow &window, const std::vector<SwerveModuleLocation> &locations) {
            const Eigen::Index moduleCount = static_cast<Eigen::Index>(locations.size());
            const double directionRadians = window.gyroYawChangeRadians / 2 + PI / 2;
            const double cosine = std::cos(directionRadians), sine = std::sin(directionRadians);
            Eigen::MatrixXd matrix(2 * moduleCount, RIGID_MOTION_SIZE);
            for (Eigen::Index i = 0; i < moduleCount; i++) {
                const SwerveModuleLocation &location = locations[static_cast<size_t>(i)];
                matrix.row(2 * i) << 1, 0, cosine * location.xMeters - sine * location.yMeters;
                matrix.row(2 * i + 1) << 0, 1, sine * location.xMeters + cosine * location.yMeters;
            }
            return matrix;
        }

        /**
         * @return what displacements of the modules leave once the rigid motion that fits them best is taken out
         */
        Eigen::MatrixXd removeRigidMotion(const Eigen::MatrixXd &displacements, const SwerveMotionWindow &window,
                                          const std::vector<SwerveModuleLocation> &locations) {
            const Eigen::MatrixXd rigidMotion = createRigidMotionMatrix(window, locations);
            return displacements - rigidMotion * (rigidMotion.transpose() * rigidMotion).ldlt().solve(rigidMotion.transpose() * displacements);
        }

        /**
         * @return a window's squared residual as a quadratic form of the corrections: what the corrected displacements leave once the
         * rigid motion that fits them best is taken out
         */
        Eigen::MatrixXd createResidualForm(const SwerveMotionWindow &window, const std::vector<SwerveModuleLocation> &locations) {
            const Eigen::MatrixXd residual = removeRigidMotion(createDisplacementMatrix(window.moduleDisplacementsMeters), window, locations);
            return residual.transpose() * residual;
        }

        std::vector<Eigen::MatrixXd> createResidualForms(const std::vector<SwerveMotionWindow> &windows,
                                                         const std::vector<SwerveModuleLocation> &locations) {
            std::vector<Eigen::MatrixXd> forms;
            forms.reserve(windows.size());
            for (const SwerveMotionWindow &window : windows)
                forms.push_back(createResidualForm(window, locations));
            return forms;
        }

        std::vector<double> getSquaredResiduals(const std::vector<Eigen::MatrixXd> &forms, const Corrections &corrections) {
            std::vector<double> squaredResiduals;
            squaredResiduals.reserve(forms.size());
            for (const Eigen::MatrixXd &form : forms)
                squaredResiduals.push_back(corrections.dot(form * corrections));
            return squaredResiduals;
        }

        /** How many coordinates of a window's residual are left once its rigid motion is fitted. */
        double getWindowDegreesOfFreedom(Eigen::Index correctionCount) {
            return static_cast<double>(correctionCount - RIGID_MOTION_SIZE);
        }

        /**
         * @return the variance of one coordinate of a window's residual, from the median window so slipping windows do not raise it: the
         * median squared residual over the median of a chi-squared value with the window's degrees of freedom
         */
        double getRobustVariance(std::vector<double> squaredResiduals, double windowDegreesOfFreedom) {
            const auto median = squaredResiduals.begin() + static_cast<std::ptrdiff_t>(squaredResiduals.size() / 2);
            std::nth_element(squaredResiduals.begin(), median, squaredResiduals.end());
            const double chiSquaredMedian = windowDegreesOfFreedom * std::pow(1 - 2 / (9 * windowDegreesOfFreedom), 3);
            return *median / chiSquaredMedian;
        }

        /**
         * @return each window's weight: 1 for a window that fits, a half at HALF_WEIGHT_STANDARD_DEVIATIONS, falling with the square
         */
        std::vector<double> getWeights(const std::vector<double> &squaredResiduals, double windowDegreesOfFreedom) {
            const double variance = getRobustVariance(squaredResiduals, windowDegreesOfFreedom);
            const double halfWeightSquaredResidual = HALF_WEIGHT_STANDARD_DEVIATIONS * HALF_WEIGHT_STANDARD_DEVIATIONS * windowDegreesOfFreedom * variance;
            std::vector<double> weights(squaredResiduals.size(), 1);
            if (!(halfWeightSquaredResidual > 0))
                return weights;
            for (size_t i = 0; i < weights.size(); i++)
                weights[i] = 1 / (1 + squaredResiduals[i] / halfWeightSquaredResidual);
            return weights;
        }

        Eigen::MatrixXd sumForms(const std::vector<Eigen::MatrixXd> &forms, const std::vector<double> &weights) {
            Eigen::MatrixXd sum = Eigen::MatrixXd::Zero(forms.front().rows(), forms.front().cols());
            for (size_t i = 0; i < forms.size(); i++)
                sum += weights[i] * forms[i];
            return sum;
        }

        /**
         * @return how the values (the factors, normalized, then the offsets) change with the corrections
         */
        Eigen::MatrixXd getValueJacobian(const Corrections &corrections) {
            const Eigen::Index moduleCount = corrections.size() / 2;
            const Eigen::VectorXd factors = getFactors(corrections);
            Eigen::MatrixXd factorJacobian = Eigen::MatrixXd::Zero(moduleCount, 2 * moduleCount);
            Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(2 * moduleCount, 2 * moduleCount);
            for (Eigen::Index i = 0; i < moduleCount; i++) {
                const double cosine = corrections(2 * i) / factors(i), sine = corrections(2 * i + 1) / factors(i);
                factorJacobian.block<1, 2>(i, 2 * i) << cosine, sine;
                jacobian.block<1, 2>(moduleCount + i, 2 * i) << -sine / factors(i), cosine / factors(i);
            }
            const Eigen::RowVectorXd meanFactorJacobian = factorJacobian.colwise().mean();
            const double meanFactor = factors.mean();
            for (Eigen::Index i = 0; i < moduleCount; i++)
                jacobian.row(i) = (factorJacobian.row(i) - factors(i) / meanFactor * meanFactorJacobian) / meanFactor;
            return jacobian;
        }

        /** What solving a set of windows gives. */
        struct Solution {
            /** The corrections that leave the least residual, also when the windows do not determine them. */
            Corrections corrections;
            /** The standard deviations of the values, as the residuals' variance gives them. */
            Eigen::VectorXd standardDeviations;
            int iterationCount = 0;
            /** Why the corrections are no result: the windows do not determine them, or the weighting did not settle. Empty when they are. */
            std::string unsolvedReason;

            bool isSolved() const {
                return unsolvedReason.empty();
            }
        };

        /**
         * @return the values' standard deviations as the residuals give them: the weighted residual variance, over the degrees of
         * freedom the windows have left after their rigid motions and the corrections, spread by how much more than the solution each
         * other direction leaves (its eigenvalue less the smallest one)
         */
        Eigen::VectorXd getStandardDeviations(const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> &eigenSolver, const Corrections &corrections,
                                              const std::vector<double> &squaredResiduals, const std::vector<double> &weights) {
            double weightedSquaredResidualSum = 0, weightSum = 0;
            for (size_t i = 0; i < weights.size(); i++) {
                weightedSquaredResidualSum += weights[i] * squaredResiduals[i];
                weightSum += weights[i];
            }
            const double freeCorrectionCount = static_cast<double>(corrections.size() - 1);
            const double degreesOfFreedom = getWindowDegreesOfFreedom(corrections.size()) * weightSum - freeCorrectionCount;
            const double variance = weightedSquaredResidualSum / std::max(1.0, degreesOfFreedom);
            const Eigen::VectorXd &eigenvalues = eigenSolver.eigenvalues();
            Eigen::MatrixXd covariance = Eigen::MatrixXd::Zero(corrections.size(), corrections.size());
            for (Eigen::Index i = 1; i < corrections.size(); i++)
                covariance += variance / (eigenvalues(i) - eigenvalues(0)) * eigenSolver.eigenvectors().col(i) * eigenSolver.eigenvectors().col(i).transpose();
            const Eigen::MatrixXd jacobian = getValueJacobian(corrections);
            return (jacobian * covariance * jacobian.transpose()).diagonal().cwiseMax(0).cwiseSqrt();
        }

        /**
         * @return whether the windows determine the corrections: every direction but the solution's leaves clearly more than the noise
         */
        bool isDetermined(const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> &eigenSolver) {
            const Eigen::VectorXd &eigenvalues = eigenSolver.eigenvalues();
            return eigenSolver.info() == Eigen::Success && eigenvalues(1) > MINIMUM_DETERMINED_EIGENVALUE_RATIO * eigenvalues(0) &&
                   eigenvalues(1) > ROUNDING_EIGENVALUE_RATIO * eigenvalues(eigenvalues.size() - 1);
        }

        /**
         * @return the direction in which the corrections change when every module's steering offset grows alike, at unit length
         */
        Eigen::VectorXd getSharedOffsetDirection(const Corrections &corrections) {
            Eigen::VectorXd direction(corrections.size());
            for (Eigen::Index i = 0; i < corrections.size(); i += 2)
                direction.segment<2>(i) << -corrections(i + 1), corrections(i);
            return direction.normalized();
        }

        /**
         * @return what the driving lacks, from the direction it determines least: the steering offset all modules share needs turning
         * while driving, and anything else is put as both
         */
        std::string describeUndetermined(const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> &eigenSolver, const Corrections &corrections) {
            const bool isSharedOffset = eigenSolver.info() == Eigen::Success &&
                                        std::abs(eigenSolver.eigenvectors().col(1).dot(getSharedOffsetDirection(corrections))) >=
                                        MINIMUM_SHARED_OFFSET_DIRECTION_COSINE;
            if (isSharedOffset)
                return "the driving does not determine the steering offset all modules share, which shows only while the robot turns: the "
                       "values need the robot both to drive and to turn, and it barely turned";
            return "the driving does not determine the modules' values: they need the robot both to drive and to turn, and the windows "
                   "hold too little of one of the two";
        }

        /**
         * Solves for the corrections that leave the least residual: the smallest eigenvector of the windows' summed forms, with the
         * windows weighted again by how well they fit until the corrections stop changing. Whether the windows determine the corrections
         * is judged with the last weights, once slipping windows no longer raise the noise.
         */
        Solution solve(const std::vector<Eigen::MatrixXd> &forms) {
            const Eigen::Index correctionCount = forms.front().rows();
            const double windowDegreesOfFreedom = getWindowDegreesOfFreedom(correctionCount);
            std::vector<double> weights(forms.size(), 1);
            Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigenSolver;
            Solution solution;
            solution.corrections = createUnchangedCorrections(correctionCount);
            bool isSettled = false;
            while (!isSettled && solution.iterationCount < MAXIMUM_ITERATION_COUNT) {
                solution.iterationCount++;
                eigenSolver.compute(sumForms(forms, weights));
                if (eigenSolver.info() != Eigen::Success)
                    break;
                const Corrections corrections = normalize(eigenSolver.eigenvectors().col(0));
                isSettled = (corrections - solution.corrections).cwiseAbs().maxCoeff() <= CONVERGED_CORRECTION_CHANGE;
                solution.corrections = corrections;
                if (!isSettled)
                    weights = getWeights(getSquaredResiduals(forms, corrections), windowDegreesOfFreedom);
            }
            if (!isDetermined(eigenSolver))
                solution.unsolvedReason = describeUndetermined(eigenSolver, solution.corrections);
            else if (!isSettled)
                solution.unsolvedReason = "the solve did not settle in " + std::to_string(MAXIMUM_ITERATION_COUNT) + " rounds of weighting the windows";
            else
                solution.standardDeviations = getStandardDeviations(eigenSolver, solution.corrections,
                                                                    getSquaredResiduals(forms, solution.corrections), weights);
            return solution;
        }

        double getResidualMeters(const std::vector<Eigen::MatrixXd> &forms, const Corrections &corrections) {
            return std::sqrt(getRobustVariance(getSquaredResiduals(forms, corrections), getWindowDegreesOfFreedom(corrections.size())));
        }

        /**
         * @return the residual per coordinate as the root of the mean square over all windows, in meters. Unlike the median window's, it
         * sees what only some of the windows hold.
         */
        double getMeanResidualMeters(const std::vector<Eigen::MatrixXd> &forms, const Corrections &corrections) {
            double squaredResidualSum = 0;
            for (const double squaredResidual : getSquaredResiduals(forms, corrections))
                squaredResidualSum += squaredResidual;
            return std::sqrt(squaredResidualSum / (static_cast<double>(forms.size()) * getWindowDegreesOfFreedom(corrections.size())));
        }

        /**
         * @return the forms of the blocks of windows, numbered in the logs' order, that are to be kept
         */
        template<typename ShouldKeepBlock>
        std::vector<Eigen::MatrixXd> selectBlocks(const std::vector<Eigen::MatrixXd> &forms, ShouldKeepBlock shouldKeepBlock) {
            std::vector<Eigen::MatrixXd> selected;
            for (size_t i = 0; i < forms.size(); i++)
                if (shouldKeepBlock(i * BLOCK_COUNT / forms.size()))
                    selected.push_back(forms[i]);
            return selected;
        }

        /**
         * @return the forms of one of the two parts: the blocks with an even number, or those with an odd one
         */
        std::vector<Eigen::MatrixXd> selectPart(const std::vector<Eigen::MatrixXd> &forms, size_t part) {
            return selectBlocks(forms, [part](size_t block) { return block % 2 == part; });
        }

        /**
         * @return the values' standard deviations as the blocks' spread gives them (a jackknife: the values are solved with each block
         * left out in turn), or nothing when the windows without some block cannot be solved. Unlike the residuals' variance, the spread
         * also sees errors that last longer than a window, such as a wheel that slips through a stretch of the log.
         */
        std::optional<Eigen::VectorXd> getBlockSpreadStandardDeviations(const std::vector<Eigen::MatrixXd> &forms) {
            std::vector<Eigen::VectorXd> values;
            Eigen::VectorXd sum = Eigen::VectorXd::Zero(forms.front().rows());
            for (size_t leftOutBlock = 0; leftOutBlock < BLOCK_COUNT; leftOutBlock++) {
                const Solution solution = solve(selectBlocks(forms, [leftOutBlock](size_t block) { return block != leftOutBlock; }));
                if (!solution.isSolved())
                    return std::nullopt;
                values.push_back(getValues(solution.corrections));
                sum += values.back();
            }
            const Eigen::VectorXd mean = sum / static_cast<double>(BLOCK_COUNT);
            Eigen::VectorXd squaredDeviationSum = Eigen::VectorXd::Zero(mean.size());
            for (const Eigen::VectorXd &value : values)
                squaredDeviationSum += (value - mean).cwiseAbs2();
            return (squaredDeviationSum * (static_cast<double>(BLOCK_COUNT - 1) / static_cast<double>(BLOCK_COUNT))).cwiseSqrt();
        }

        /**
         * @return each value's standard deviation: the larger of what the residuals' variance and the blocks' spread give, or the
         * first alone when the spread is unknown
         */
        Eigen::VectorXd getReportedStandardDeviations(const Solution &solution, const std::optional<Eigen::VectorXd> &blockSpread) {
            return blockSpread.has_value() ? Eigen::VectorXd(solution.standardDeviations.cwiseMax(blockSpread.value())) : solution.standardDeviations;
        }

        /** What some windows say of the corrections and of the steering lag together: their squared residual's second and first derivatives. */
        struct LagEquations {
            Eigen::MatrixXd corrections;
            Eigen::VectorXd correctionsAndLag;
            double lag = 0;
            double residualAndLag = 0;

            explicit LagEquations(Eigen::Index correctionCount)
                    : corrections(Eigen::MatrixXd::Zero(correctionCount, correctionCount)), correctionsAndLag(Eigen::VectorXd::Zero(correctionCount)) {
            }

            void add(const LagEquations &other) {
                corrections += other.corrections;
                correctionsAndLag += other.correctionsAndLag;
                lag += other.lag;
                residualAndLag += other.residualAndLag;
            }
        };

        /**
         * @return a window's part of the equations, times its weight, around the given corrections
         */
        LagEquations createLagEquations(const SwerveMotionWindow &window, const std::vector<SwerveModuleLocation> &locations,
                                        const Eigen::MatrixXd &form, double weight, const Corrections &corrections) {
            const Eigen::MatrixXd displacements = createDisplacementMatrix(window.moduleDisplacementsMeters);
            const Eigen::VectorXd lagDisplacements = createDisplacementMatrix(window.moduleDisplacementsPerSteeringLag) * corrections;
            const Eigen::VectorXd lagResidual = removeRigidMotion(lagDisplacements, window, locations);
            LagEquations equations(corrections.size());
            equations.corrections = weight * form;
            equations.correctionsAndLag = weight * displacements.transpose() * lagResidual;
            equations.lag = weight * lagResidual.squaredNorm();
            equations.residualAndLag = equations.correctionsAndLag.dot(corrections);
            return equations;
        }

        struct LagSolution {
            double lagSeconds = NAN;
            /** How the corrections change with the lag. */
            Eigen::VectorXd correctionChangePerSecond;
            /** What the windows know of the lag once the corrections are free: over the residuals' variance, its inverse variance. */
            double information = 0;
        };

        /**
         * Solves for the lag and small changes of the corrections together. The corrections keep their length, and the noise, which every
         * direction of theirs holds alike, is taken out, as the eigenvector solve does.
         */
        std::optional<LagSolution> solveLag(const LagEquations &equations, const Corrections &corrections) {
            const Eigen::Index size = corrections.size();
            const Eigen::VectorXd unitCorrections = corrections.normalized();
            const double noise = unitCorrections.dot(equations.corrections * unitCorrections);
            const double scale = equations.corrections.trace() / static_cast<double>(size);
            const Eigen::MatrixXd system = equations.corrections - noise * Eigen::MatrixXd::Identity(size, size) +
                                           scale * unitCorrections * unitCorrections.transpose();
            const Eigen::LDLT<Eigen::MatrixXd> decomposition(system);
            if (decomposition.info() != Eigen::Success || !decomposition.isPositive())
                return std::nullopt;
            const Eigen::VectorXd acrossLag = equations.correctionsAndLag - unitCorrections * unitCorrections.dot(equations.correctionsAndLag);
            const Eigen::VectorXd residual = equations.corrections * corrections;
            const Eigen::VectorXd acrossResidual = residual - unitCorrections * unitCorrections.dot(residual);
            LagSolution solution;
            solution.correctionChangePerSecond = -decomposition.solve(acrossLag);
            solution.information = equations.lag + acrossLag.dot(solution.correctionChangePerSecond);
            if (!(solution.information > ROUNDING_EIGENVALUE_RATIO * equations.lag))
                return std::nullopt;
            solution.lagSeconds = -(equations.residualAndLag + acrossResidual.dot(solution.correctionChangePerSecond)) / solution.information;
            return solution;
        }

        /**
         * @return how much older the steering angles are than the distances, around the given corrections, with the larger of the residuals'
         * and the blocks' standard deviation. Unknown when the driving does not tell a lag from the corrections, with all the windows or
         * without one of the blocks.
         */
        SwerveSteeringLag fitSteeringLag(const std::vector<SwerveMotionWindow> &windows, const std::vector<SwerveModuleLocation> &locations,
                                         const std::vector<Eigen::MatrixXd> &forms, const Corrections &corrections) {
            const std::vector<double> squaredResiduals = getSquaredResiduals(forms, corrections);
            const double windowDegreesOfFreedom = getWindowDegreesOfFreedom(corrections.size());
            const std::vector<double> weights = getWeights(squaredResiduals, windowDegreesOfFreedom);
            std::vector<LagEquations> blocks(BLOCK_COUNT, LagEquations(corrections.size()));
            for (size_t i = 0; i < windows.size(); i++)
                blocks[i * BLOCK_COUNT / windows.size()].add(createLagEquations(windows[i], locations, forms[i], weights[i], corrections));
            const auto solveWithout = [&](size_t leftOutBlock) {
                LagEquations sum(corrections.size());
                for (size_t block = 0; block < BLOCK_COUNT; block++)
                    if (block != leftOutBlock)
                        sum.add(blocks[block]);
                return solveLag(sum, corrections);
            };

            const std::optional<LagSolution> solution = solveWithout(BLOCK_COUNT);
            if (!solution.has_value())
                return SwerveSteeringLag();
            std::vector<double> lags;
            for (size_t leftOutBlock = 0; leftOutBlock < BLOCK_COUNT; leftOutBlock++) {
                const std::optional<LagSolution> partSolution = solveWithout(leftOutBlock);
                if (!partSolution.has_value())
                    return SwerveSteeringLag();
                lags.push_back(partSolution->lagSeconds);
            }
            const double mean = std::accumulate(lags.begin(), lags.end(), 0.0) / static_cast<double>(BLOCK_COUNT);
            double squaredDeviationSum = 0;
            for (const double lagSeconds : lags)
                squaredDeviationSum += (lagSeconds - mean) * (lagSeconds - mean);
            const double blockVariance = squaredDeviationSum * static_cast<double>(BLOCK_COUNT - 1) / static_cast<double>(BLOCK_COUNT);
            const double residualVariance = getRobustVariance(squaredResiduals, windowDegreesOfFreedom) / solution->information;

            SwerveSteeringLag lag;
            lag.lagSeconds = solution->lagSeconds;
            lag.standardDeviationSeconds = std::sqrt(std::max(blockVariance, residualVariance));
            const Eigen::VectorXd valueChanges = getValueJacobian(corrections) * solution->correctionChangePerSecond;
            lag.offsetChangePerSecondRadians = valueChanges.tail(corrections.size() / 2).cwiseAbs().maxCoeff();
            return lag;
        }

        std::string format(const char *pattern, double value) {
            char text[64];
            std::snprintf(text, sizeof(text), pattern, value);
            return text;
        }

        std::string formatFactor(double factor) {
            return format("%.5f", factor);
        }

        std::string formatDegrees(double radians) {
            return format("%+.3f", radians * DEGREES_PER_RADIAN);
        }

        std::string formatMillimeters(double meters) {
            return format("%.2f", meters * MILLIMETERS_PER_METER);
        }

        bool hasSameLocations(const std::vector<SwerveModuleLocation> &first, const std::vector<SwerveModuleLocation> &second) {
            if (first.size() != second.size())
                return false;
            for (size_t i = 0; i < first.size(); i++)
                if (first[i].xMeters != second[i].xMeters || first[i].yMeters != second[i].yMeters)
                    return false;
            return true;
        }

        /**
         * @return nothing for locations a drivetrain can have, or what is wrong with them
         */
        std::optional<std::string> findUnusableLocations(const std::vector<SwerveModuleLocation> &locations) {
            if (locations.size() < MINIMUM_MODULE_COUNT)
                return "The swerve calibration needs at least " + std::to_string(MINIMUM_MODULE_COUNT) + " modules, and the config's "
                       "swerveModuleLocations has " + std::to_string(locations.size());
            bool isAllAtOnePlace = true;
            for (size_t i = 0; i < locations.size(); i++) {
                if (!std::isfinite(locations[i].xMeters) || !std::isfinite(locations[i].yMeters))
                    return "The config's swerveModuleLocations[" + std::to_string(i) + "] is not a finite number";
                isAllAtOnePlace &= hasSameLocations({locations[i]}, {locations.front()});
            }
            if (isAllAtOnePlace)
                return std::string("The config's swerveModuleLocations are all at one place: set each module's location relative to the "
                                   "robot's center");
            return std::nullopt;
        }

        /**
         * @return whether the segments can be solved together: each has its readings and locations a drivetrain can have, and all have
         * the same locations
         */
        bool areSegmentsUsable(const std::vector<LogSegment> &segments, std::string &errorMessage) {
            if (segments.empty()) {
                errorMessage = "The swerve calibration needs a batch file";
                return false;
            }
            for (const LogSegment &segment : segments) {
                if (!hasSwerveModuleReadings(segment, errorMessage))
                    return false;
                if (const std::optional<std::string> unusableLocations = findUnusableLocations(segment.config.swerveModuleLocations)) {
                    errorMessage = segment.name + ": " + unusableLocations.value();
                    return false;
                }
                if (!hasSameLocations(segment.config.swerveModuleLocations, segments.front().config.swerveModuleLocations)) {
                    errorMessage = segment.name + " has other swerve module locations than " + segments.front().name +
                                   ": calibrate each robot from its own logs";
                    return false;
                }
            }
            return true;
        }

        /**
         * Checks that the segments can be solved together, and cuts them into windows.
         */
        std::optional<SwerveMotionWindows> collectWindows(const std::vector<LogSegment> &segments, std::string &errorMessage) {
            if (!areSegmentsUsable(segments, errorMessage))
                return std::nullopt;
            SwerveMotionWindows windows;
            for (const LogSegment &segment : segments)
                addMotionWindows(segment, windows);
            return windows;
        }

        std::string describeLeftOutSteps(const LeftOutStepCounts &counts, size_t timeGapCount) {
            std::ostringstream out;
            out << counts.collision << " in a collision, " << counts.gyroJump << " with a gyro jump, " << counts.unusableTime
                << " without a duration, " << counts.unusableReading << " with a reading no sensor gives, " << counts.steeringJump
                << " with a steering angle set anew, " << counts.tooSlow << " standing still or creeping, " << counts.unfinishedWindow
                << " in a stretch cut short by one of these or by one of " << timeGapCount << " gaps in time";
            return out.str();
        }

        const char *const LOCATIONS_ADVICE = "Check that the config's swerveModuleLocations are in the order of the modules given to the "
                                             "step builder, with x forward and y to the left, and that the steering angles are "
                                             "counter-clockwise positive";

        /**
         * @return nothing for values a drivetrain can have, or what is wrong with the first module whose values are not
         */
        std::optional<std::string> findImplausibleModule(const Corrections &corrections) {
            const Eigen::VectorXd factors = getFactors(corrections), offsetsRadians = getOffsetsRadians(corrections);
            for (Eigen::Index i = 0; i < factors.size(); i++) {
                if (std::abs(factors(i) - 1) <= MAXIMUM_PLAUSIBLE_FACTOR_DIFFERENCE && std::abs(offsetsRadians(i)) <= MAXIMUM_PLAUSIBLE_OFFSET_RADIANS)
                    continue;
                return "Module " + std::to_string(i) + " came out with a wheel radius factor of " + formatFactor(factors(i)) +
                       " and a steering offset change of " + formatDegrees(offsetsRadians(i)) + " deg, which no working drivetrain has. " +
                       LOCATIONS_ADVICE;
            }
            return std::nullopt;
        }

        /** The module locations in another order, mirrored or not. */
        struct LocationsLayout {
            /** For each module, the index of the location it is given. */
            std::vector<size_t> order;
            bool isMirrored = false;
        };

        std::vector<SwerveModuleLocation> applyLayout(const std::vector<SwerveModuleLocation> &locations, const LocationsLayout &layout) {
            std::vector<SwerveModuleLocation> changedLocations;
            for (const size_t index : layout.order)
                changedLocations.push_back({locations[index].xMeters, layout.isMirrored ? -locations[index].yMeters : locations[index].yMeters});
            return changedLocations;
        }

        void addLayout(const std::vector<size_t> &order, std::vector<LocationsLayout> &layouts) {
            layouts.push_back({order, false});
            layouts.push_back({order, true});
        }

        /**
         * @return every other layout of the locations a mistake in the config gives: with y negated, in another order, and both. Every
         * other order for up to MAXIMUM_REORDERED_MODULE_COUNT modules, and every swap of two locations for more.
         */
        std::vector<LocationsLayout> createOtherLayouts(size_t moduleCount) {
            std::vector<size_t> order(moduleCount);
            std::iota(order.begin(), order.end(), size_t(0));
            std::vector<LocationsLayout> layouts = {{order, true}};
            if (moduleCount <= MAXIMUM_REORDERED_MODULE_COUNT) {
                while (std::next_permutation(order.begin(), order.end()))
                    addLayout(order, layouts);
                return layouts;
            }
            for (size_t first = 0; first < moduleCount; first++) {
                for (size_t second = first + 1; second < moduleCount; second++) {
                    std::swap(order[first], order[second]);
                    addLayout(order, layouts);
                    std::swap(order[first], order[second]);
                }
            }
            return layouts;
        }

        std::string describeLayout(const LocationsLayout &layout) {
            std::string description;
            if (!std::is_sorted(layout.order.begin(), layout.order.end())) {
                description = "in the order";
                for (size_t i = 0; i < layout.order.size(); i++)
                    description += (i == 0 ? " " : ", ") + std::to_string(layout.order[i]);
            }
            if (layout.isMirrored)
                description += description.empty() ? "with y negated" : ", with y negated";
            return description;
        }

        /**
         * A wrong layout of the locations cannot be seen in the values: the solve then fits the driving as if the robot did not turn,
         * with values that may look sound, and a residual that grows with the turning only. So the other layouts are solved too.
         *
         * @return nothing for locations that fit the driving, or what is wrong when another layout of them leaves less than
         * MAXIMUM_OTHER_LAYOUT_RESIDUAL_RATIO of their residual, with values the driving determines and a drivetrain can have
         */
        std::optional<std::string> findBetterFittingLayout(const std::vector<SwerveMotionWindow> &windows,
                                                           const std::vector<SwerveModuleLocation> &locations, double residualMeters) {
            std::optional<LocationsLayout> bestLayout;
            double bestResidualMeters = NAN;
            double maximumResidualMeters = MAXIMUM_OTHER_LAYOUT_RESIDUAL_RATIO * residualMeters;
            for (const LocationsLayout &layout : createOtherLayouts(locations.size())) {
                const std::vector<Eigen::MatrixXd> forms = createResidualForms(windows, applyLayout(locations, layout));
                const Solution solution = solve(forms);
                const double layoutResidualMeters = getMeanResidualMeters(forms, solution.corrections);
                if (!solution.isSolved() || !(layoutResidualMeters < maximumResidualMeters) || findImplausibleModule(solution.corrections).has_value())
                    continue;
                bestLayout = layout;
                bestResidualMeters = layoutResidualMeters;
                maximumResidualMeters = CLEARLY_LOWER_RESIDUAL_RATIO * layoutResidualMeters;
            }
            if (!bestLayout.has_value())
                return std::nullopt;
            return "The modules' readings do not fit the config's swerveModuleLocations as they are (a kinematic residual of " +
                   formatMillimeters(residualMeters) + " mm over all windows), and fit them " + describeLayout(bestLayout.value()) + " (" +
                   formatMillimeters(bestResidualMeters) + " mm), or that layout turned by half a turn, which driving cannot tell from "
                   "it. " + LOCATIONS_ADVICE;
        }

        /**
         * @return nothing for windows that give a result, or why they give none: the locations are wrong, the driving does not determine
         * the values, or the values are no drivetrain's. In this order, since wrong locations look like either of the others.
         */
        std::optional<std::string> findUnusableInput(const std::vector<SwerveMotionWindow> &windows, const std::vector<SwerveModuleLocation> &locations,
                                                     const std::vector<Eigen::MatrixXd> &forms, const Solution &solution) {
            const double meanResidualMeters = getMeanResidualMeters(forms, solution.corrections);
            if (const std::optional<std::string> betterFittingLayout = findBetterFittingLayout(windows, locations, meanResidualMeters))
                return betterFittingLayout;
            if (!solution.isSolved())
                return "No result: " + solution.unsolvedReason;
            return findImplausibleModule(solution.corrections);
        }

        void countTurns(const std::vector<SwerveMotionWindow> &windows, SwerveCalibrationResult &result) {
            for (const SwerveMotionWindow &window : windows)
                (window.gyroYawChangeRadians > 0 ? result.leftTurns : result.rightTurns) += std::abs(window.gyroYawChangeRadians) / (2 * PI);
            const double moreTurns = std::max(result.leftTurns, result.rightTurns), fewerTurns = std::min(result.leftTurns, result.rightTurns);
            if (moreTurns > ONE_SIDED_TURNING_RATIO * fewerTurns)
                result.warnings.push_back("The robot turned mostly one way. A module whose readings arrive later than the gyro's reads as a "
                                          "steering offset while turning, which turning both ways cancels");
        }

        /** The values of one part of the logs, and how the two parts were checked against each other. */
        struct PartCheck {
            Solution first;
            Solution second;

            bool isSolved() const {
                return first.isSolved() && second.isSolved();
            }
        };

        /**
         * @return the fewest windows a part's values must lower the residual of, for it to be more than chance
         */
        size_t getMinimumLoweredWindowCount(size_t windowCount) {
            const double count = static_cast<double>(windowCount);
            return static_cast<size_t>(std::floor(count / 2 + HELD_OUT_STANDARD_DEVIATIONS * std::sqrt(count) / 2)) + 1;
        }

        /**
         * @return how the values fitted on the other part do on a part's windows
         */
        SwerveHeldOutPart checkHeldOut(const std::vector<Eigen::MatrixXd> &forms, const Corrections &otherPartCorrections) {
            const Corrections unchanged = createUnchangedCorrections(forms.front().rows());
            const std::vector<double> startSquaredResiduals = getSquaredResiduals(forms, unchanged);
            const std::vector<double> squaredResiduals = getSquaredResiduals(forms, otherPartCorrections);
            SwerveHeldOutPart heldOut;
            heldOut.windowCount = forms.size();
            heldOut.minimumLoweredWindowCount = getMinimumLoweredWindowCount(forms.size());
            for (size_t i = 0; i < forms.size(); i++)
                heldOut.loweredWindowCount += squaredResiduals[i] < startSquaredResiduals[i] ? 1 : 0;
            heldOut.startResidualMeters = getResidualMeters(forms, unchanged);
            heldOut.residualMeters = getResidualMeters(forms, otherPartCorrections);
            return heldOut;
        }

        PartCheck checkParts(const std::vector<Eigen::MatrixXd> &forms, SwerveCalibrationResult &result) {
            PartCheck check;
            const std::vector<Eigen::MatrixXd> firstForms = selectPart(forms, 0), secondForms = selectPart(forms, 1);
            check.first = solve(firstForms);
            check.second = solve(secondForms);
            if (!check.isSolved())
                return check;
            result.heldOutParts = {checkHeldOut(firstForms, check.second.corrections), checkHeldOut(secondForms, check.first.corrections)};
            result.heldOutStartResidualMeters = (result.heldOutParts[0].startResidualMeters + result.heldOutParts[1].startResidualMeters) / 2;
            result.heldOutResidualMeters = (result.heldOutParts[0].residualMeters + result.heldOutParts[1].residualMeters) / 2;
            return check;
        }

        bool isResidualLowered(const SwerveHeldOutPart &heldOut) {
            return heldOut.loweredWindowCount >= heldOut.minimumLoweredWindowCount;
        }

        std::string describeHeldOutResiduals(const SwerveCalibrationResult &result) {
            return formatMillimeters(result.heldOutStartResidualMeters) + " mm without the values, " +
                   formatMillimeters(result.heldOutResidualMeters) + " mm with them";
        }

        /**
         * @return why no value of the result is confirmed, or nothing when each value is left to check on its own
         */
        std::optional<std::string> findUnconfirmedReason(const SwerveCalibrationResult &result, const PartCheck &check) {
            if (!check.isSolved())
                return "not confirmed: in one part of the logs alone, " + (check.first.isSolved() ? check.second : check.first).unsolvedReason;
            if (!result.hasBlockSpread)
                return std::string("not confirmed: without one of their eighths the logs do not determine the values, so how far the "
                                   "values spread over the logs is unknown, and the standard deviations are those of the residuals alone");
            for (const SwerveHeldOutPart &heldOut : result.heldOutParts)
                if (!isResidualLowered(heldOut))
                    return "not confirmed: the logs show no module error to correct, or none that holds through them. One part's values "
                           "lower the kinematic residual in " + std::to_string(heldOut.loweredWindowCount) + " of the other part's " +
                           std::to_string(heldOut.windowCount) + " windows, and fewer than " +
                           std::to_string(heldOut.minimumLoweredWindowCount) + " is what chance gives (" + describeHeldOutResiduals(result) + ")";
            return std::nullopt;
        }

        std::string describeLag(const SwerveSteeringLag &lag) {
            return "the steering angles look " + format("%.1f", std::abs(lag.lagSeconds) * MILLISECONDS_PER_SECOND) + " ms " +
                   (lag.lagSeconds > 0 ? "older" : "newer") + " than the distances";
        }

        /**
         * @return why no steering offset is confirmed though the result has no reason against it, or nothing when each is left to check on
         * its own
         */
        std::optional<std::string> findUnconfirmedOffsetReason(const SwerveSteeringLag &lag) {
            if (!(lag.standardDeviationSeconds * lag.offsetChangePerSecondRadians <= MAXIMUM_CONFIRMING_OFFSET_STANDARD_DEVIATION_RADIANS))
                return std::string("not confirmed: the driving does not tell a steering offset from steering angles older or newer than the "
                                   "distances. Steer about as much each way");
            const double offsetChangeRadians = std::abs(lag.lagSeconds) * lag.offsetChangePerSecondRadians;
            if (!lag.isClear() || offsetChangeRadians <= MAXIMUM_LAG_OFFSET_CHANGE_RADIANS)
                return std::nullopt;
            return "not confirmed: " + describeLag(lag) + ", which moves the offsets by up to " +
                   format("%.2f", offsetChangeRadians * DEGREES_PER_RADIAN) + " deg";
        }

        /** What confirming one kind of value takes: its limit, and how it is written. */
        struct ValueConfirmationRule {
            double maximumStandardDeviation;
            std::string (*format)(double value);
            const char *unit;
        };

        /**
         * Sets a value's confirmation: the whole result's reason when it has one; otherwise the value is confirmed when it is certain
         * enough.
         */
        void confirmValue(SwerveModuleValue &value, const ValueConfirmationRule &rule, const std::optional<std::string> &unconfirmedReason) {
            value.isConfirmed = false;
            if (unconfirmedReason.has_value()) {
                value.confirmation = unconfirmedReason.value();
                return;
            }
            const std::string partValues = "the parts give " + rule.format(value.firstPartValue) + " and " + rule.format(value.secondPartValue) + rule.unit;
            value.isConfirmed = value.standardDeviation <= rule.maximumStandardDeviation;
            value.confirmation = value.isConfirmed ? "confirmed: " + partValues : "not confirmed: too uncertain (" + partValues + ")";
        }

        SwerveModuleValue createValue(Eigen::Index index, const Eigen::VectorXd &values, const Eigen::VectorXd &standardDeviations,
                                      const PartCheck &check) {
            SwerveModuleValue value;
            value.value = values(index);
            value.standardDeviation = standardDeviations(index);
            if (check.isSolved()) {
                value.firstPartValue = getValues(check.first.corrections)(index);
                value.secondPartValue = getValues(check.second.corrections)(index);
            }
            return value;
        }

        void fillModules(const std::vector<SwerveModuleLocation> &locations, const Solution &solution, const Eigen::VectorXd &standardDeviations,
                         const PartCheck &check, SwerveCalibrationResult &result) {
            const Eigen::Index moduleCount = static_cast<Eigen::Index>(locations.size());
            const Eigen::VectorXd values = getValues(solution.corrections);
            for (Eigen::Index i = 0; i < moduleCount; i++) {
                SwerveModuleResult module;
                module.location = locations[static_cast<size_t>(i)];
                module.wheelRadiusFactor = createValue(i, values, standardDeviations, check);
                module.steeringOffsetChangeRadians = createValue(moduleCount + i, values, standardDeviations, check);
                result.modules.push_back(module);
            }
        }

        std::string describeLoweredWindows(const SwerveHeldOutPart &heldOut) {
            return std::to_string(heldOut.loweredWindowCount) + " of " + std::to_string(heldOut.windowCount);
        }

        void confirm(const PartCheck &check, SwerveCalibrationResult &result) {
            static const ValueConfirmationRule FACTOR_RULE = {MAXIMUM_CONFIRMING_FACTOR_STANDARD_DEVIATION, formatFactor, ""};
            static const ValueConfirmationRule OFFSET_RULE = {MAXIMUM_CONFIRMING_OFFSET_STANDARD_DEVIATION_RADIANS, formatDegrees, " deg"};
            const std::optional<std::string> unconfirmedReason = findUnconfirmedReason(result, check);
            const std::optional<std::string> unconfirmedOffsetReason = unconfirmedReason.has_value() ? unconfirmedReason
                                                                                                    : findUnconfirmedOffsetReason(result.steeringLag);
            if (result.steeringLag.isClear())
                result.warnings.push_back(describeLag(result.steeringLag) + ", which makes the odometry worse too: read them at the same time, "
                                          "in one synchronized read of all the signals");
            size_t unconfirmedCount = 0;
            for (SwerveModuleResult &module : result.modules) {
                confirmValue(module.wheelRadiusFactor, FACTOR_RULE, unconfirmedReason);
                confirmValue(module.steeringOffsetChangeRadians, OFFSET_RULE, unconfirmedOffsetReason);
                unconfirmedCount += (module.wheelRadiusFactor.isConfirmed ? 0 : 1) + (module.steeringOffsetChangeRadians.isConfirmed ? 0 : 1);
            }
            result.isConfirmed = !unconfirmedReason.has_value() && unconfirmedCount == 0;
            if (unconfirmedReason.has_value()) {
                result.confirmation = unconfirmedReason.value();
                return;
            }
            const std::string residualDrop = "each part's values lower the kinematic residual in most of the other part's windows (" +
                                             describeLoweredWindows(result.heldOutParts[0]) + " and " +
                                             describeLoweredWindows(result.heldOutParts[1]) + "; " + describeHeldOutResiduals(result) + ")";
            if (result.isConfirmed)
                result.confirmation = "confirmed by the logs' two parts: every value is certain enough, and " + residualDrop;
            else
                result.confirmation = "not confirmed: " + std::to_string(unconfirmedCount) + " of the " + std::to_string(2 * result.modules.size()) +
                                      " values are not (each below); " + residualDrop;
        }

        nlohmann::json toJsonNumber(double value) {
            return std::isnan(value) ? nlohmann::json(nullptr) : nlohmann::json(value);
        }

        nlohmann::json toJson(const SwerveModuleValue &value) {
            return {{"value", value.value}, {"standardDeviation", value.standardDeviation},
                    {"parts", {toJsonNumber(value.firstPartValue), toJsonNumber(value.secondPartValue)}},
                    {"confirmed", value.isConfirmed}, {"confirmation", value.confirmation}};
        }

        void describeModule(size_t index, const SwerveModuleResult &module, std::ostringstream &out) {
            const SwerveModuleValue &factor = module.wheelRadiusFactor, &offset = module.steeringOffsetChangeRadians;
            out << "  module " << index << ", at (" << format("%.4f", module.location.xMeters) << ", " << format("%.4f", module.location.yMeters)
                << ") m:\n";
            out << "    wheel radius factor:    " << formatFactor(factor.value) << " (std dev " << formatFactor(factor.standardDeviation) << "); "
                << factor.confirmation << "\n";
            out << "    steering offset change: " << formatDegrees(offset.value) << " deg (std dev "
                << format("%.3f", offset.standardDeviation * DEGREES_PER_RADIAN) << " deg), which is " << format("%+.6f", offset.value / (2 * PI))
                << " rotations; " << offset.confirmation << "\n";
        }
    }

    bool SwerveSteeringLag::isClear() const {
        return std::abs(lagSeconds) >= std::max(MINIMUM_CLEAR_LAG_SECONDS, CLEAR_LAG_STANDARD_DEVIATIONS * standardDeviationSeconds);
    }

    std::optional<SwerveCalibrationResult> calibrateSwerveModules(const std::vector<LogSegment> &segments, std::string &errorMessage) {
        const std::optional<SwerveMotionWindows> windows = collectWindows(segments, errorMessage);
        if (!windows.has_value())
            return std::nullopt;
        if (windows->windows.size() < MINIMUM_WINDOW_COUNT) {
            errorMessage = "Too little driving: " + std::to_string(windows->windows.size()) + " windows of driving (at least " +
                           std::to_string(MINIMUM_WINDOW_COUNT) + " needed). Drive and turn the robot for a minute or more. Of the " +
                           std::to_string(windows->stepCount) + " odometry steps, left out: " + describeLeftOutSteps(windows->leftOutSteps, windows->timeGapCount);
            return std::nullopt;
        }
        const std::vector<SwerveModuleLocation> &locations = segments.front().config.swerveModuleLocations;
        const std::vector<Eigen::MatrixXd> forms = createResidualForms(windows->windows, locations);
        const Solution solution = solve(forms);
        if (const std::optional<std::string> unusableInput = findUnusableInput(windows->windows, locations, forms, solution)) {
            errorMessage = unusableInput.value();
            return std::nullopt;
        }

        SwerveCalibrationResult result;
        result.windowCount = windows->windows.size();
        result.stepCount = windows->stepCount;
        result.leftOutSteps = windows->leftOutSteps;
        result.timeGapCount = windows->timeGapCount;
        result.iterationCount = solution.iterationCount;
        result.startResidualMeters = getResidualMeters(forms, createUnchangedCorrections(forms.front().rows()));
        result.residualMeters = getResidualMeters(forms, solution.corrections);
        for (const LogSegment &segment : segments)
            result.usedSegments.push_back(segment.name);
        countTurns(windows->windows, result);
        const PartCheck check = checkParts(forms, result);
        const std::optional<Eigen::VectorXd> blockSpread = getBlockSpreadStandardDeviations(forms);
        result.hasBlockSpread = blockSpread.has_value();
        result.steeringLag = fitSteeringLag(windows->windows, locations, forms, solution.corrections);
        fillModules(locations, solution, getReportedStandardDeviations(solution, blockSpread), check, result);
        confirm(check, result);
        return result;
    }

    std::string formatSwerveReport(const SwerveCalibrationResult &result) {
        std::ostringstream out;
        out << "Swerve modules: each module's wheel radius factor and steering offset change, from " << result.windowCount
            << " windows of driving, with " << format("%.1f", result.leftTurns) << " turns left and " << format("%.1f", result.rightTurns)
            << " right\n";
        out << "  " << result.confirmation << "\n";
        out << "  kinematic residual: " << formatMillimeters(result.startResidualMeters) << " mm as the modules are, "
            << formatMillimeters(result.residualMeters) << " mm with the values (solved in " << result.iterationCount << " rounds)\n";
        for (size_t i = 0; i < result.modules.size(); i++)
            describeModule(i, result.modules[i], out);
        out << "  How to apply the values, in the drivetrain's own constants (the library applies none of them):\n"
               "    Wheel radius: multiply each module's wheel radius by its factor. The factors' mean is 1: they say how the modules differ.\n"
               "    The scale all wheels share is gtsamcalibrator odometry's result, so applying both corrects nothing twice.\n"
               "    Steering offset: the change is added to the steering angle the robot code reads, counter-clockwise positive. An offset that\n"
               "    is added to the encoder's raw angle, as a CANcoder's MagnetOffset is, becomes the old offset plus the change (in rotations\n"
               "    for a MagnetOffset). An offset the code subtracts from the raw angle becomes the old offset minus the change.\n";
        out << "  Limits: the module locations are taken as exact, the gyro's scale is not estimated and does not reach the values, and a\n"
               "  wheel that spins more than the others through the whole log reads as a smaller wheel, one that drags as a larger one.\n";
        out << "  odometry steps: " << result.stepCount << "; left out: " << describeLeftOutSteps(result.leftOutSteps, result.timeGapCount) << "\n";
        out << "Segments used: " << result.usedSegments.size() << "\n";
        for (const std::string &warning : result.warnings)
            out << "warning: " << warning << "\n";
        return out.str();
    }

    nlohmann::json toJson(const SwerveCalibrationResult &result) {
        nlohmann::json modules = nlohmann::json::array();
        for (size_t i = 0; i < result.modules.size(); i++) {
            const SwerveModuleResult &module = result.modules[i];
            nlohmann::json offset = toJson(module.steeringOffsetChangeRadians);
            offset["degrees"] = module.steeringOffsetChangeRadians.value * DEGREES_PER_RADIAN;
            offset["rotations"] = module.steeringOffsetChangeRadians.value / (2 * PI);
            modules.push_back({{"index", i}, {"location", {{"x", module.location.xMeters}, {"y", module.location.yMeters}}},
                               {"wheelRadiusFactor", toJson(module.wheelRadiusFactor)}, {"steeringOffsetChangeRadians", offset}});
        }
        nlohmann::json heldOutParts = nlohmann::json::array();
        for (const SwerveHeldOutPart &heldOut : result.heldOutParts)
            heldOutParts.push_back({{"windows", heldOut.windowCount}, {"loweredWindows", heldOut.loweredWindowCount},
                                    {"minimumLoweredWindows", heldOut.minimumLoweredWindowCount},
                                    {"kinematicResidualMeters", {{"start", heldOut.startResidualMeters}, {"withValues", heldOut.residualMeters}}}});
        const LeftOutStepCounts &leftOut = result.leftOutSteps;
        return {
                {"modules", modules},
                {"confirmed", result.isConfirmed},
                {"confirmation", result.confirmation},
                {"kinematicResidualMeters", {{"start", toJsonNumber(result.startResidualMeters)}, {"withValues", toJsonNumber(result.residualMeters)},
                                             {"heldOutStart", toJsonNumber(result.heldOutStartResidualMeters)},
                                             {"heldOutWithValues", toJsonNumber(result.heldOutResidualMeters)}}},
                {"heldOutParts", heldOutParts},
                {"hasSpreadOverEighths", result.hasBlockSpread},
                {"windows", result.windowCount},
                {"turns", {{"left", result.leftTurns}, {"right", result.rightTurns}}},
                {"steeringLagSeconds", {{"value", toJsonNumber(result.steeringLag.lagSeconds)},
                                        {"standardDeviation", std::isfinite(result.steeringLag.standardDeviationSeconds)
                                                              ? nlohmann::json(result.steeringLag.standardDeviationSeconds)
                                                              : nlohmann::json(nullptr)}}},
                {"iterations", result.iterationCount},
                {"steps", {{"total", result.stepCount},
                           {"timeGaps", result.timeGapCount},
                           {"leftOut", {{"collision", leftOut.collision}, {"gyroJump", leftOut.gyroJump}, {"unusableTime", leftOut.unusableTime},
                                        {"unusableReading", leftOut.unusableReading},
                                        {"steeringJump", leftOut.steeringJump}, {"tooSlow", leftOut.tooSlow},
                                        {"unfinishedWindow", leftOut.unfinishedWindow}}}}},
                {"segments", {{"used", result.usedSegments}}},
                {"warnings", result.warnings}
        };
    }
}
