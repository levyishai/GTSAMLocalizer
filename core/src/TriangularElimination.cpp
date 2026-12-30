#include "gtsamlocalizer/TriangularElimination.h"

#include "gtsamlocalizer/OrderedFixedLagSmoother.h"

#include <gtsam/base/Matrix.h>
#include <gtsam/base/VerticalBlockMatrix.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianConditional.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>

#include <Eigen/QR>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <utility>
#include <vector>

namespace gtsamlocalizer::TriangularElimination {
    namespace {
        /**
         * The smallest triangle worth keeping, in rows. Below it the whole clique is small, and GTSAM's factorization of all of it
         * costs no more than taking it apart here.
         */
        constexpr Eigen::Index MINIMUM_TRIANGLE_ROWS = 24;
        /**
         * How many of the triangle's columns are folded before their reflections are applied to the rest. Small, so a row that
         * starts inside a panel is not carried through many columns for nothing, and large enough for the products to pay.
         */
        constexpr Eigen::Index PANEL_COLUMNS = 16;

        using EliminationResult = gtsam::GaussianFactorGraph::EliminationResult;
        using JacobianFactors = std::vector<std::shared_ptr<gtsam::JacobianFactor>>;
        /**
         * Each variable's dimension, in the order of the keys. A sorted list and not a map, since it is made for every clique, the
         * small ones of a match too, where a map's allocations would cost more than the elimination's own bookkeeping.
         */
        using Dimensions = std::vector<std::pair<gtsam::Key, Eigen::Index>>;
        /** Each variable's first column, by key. */
        using IndexByKey = std::map<gtsam::Key, Eigen::Index>;

        /** The factors other than the triangular one, by where their rows go. */
        struct OtherFactors {
            /** The factors with a variable outside the triangle. */
            JacobianFactors active;
            /** The factors on the triangle's variables alone, each with the first of the triangle's columns it has, ordered by it. */
            std::vector<std::pair<Eigen::Index, std::shared_ptr<gtsam::JacobianFactor>>> onTriangleAlone;
        };

        bool isPose(gtsam::Key key) {
            return gtsam::Symbol(key).chr() == OrderedFixedLagSmoother::POSE_SYMBOL;
        }

        bool hasPosesAlone(const gtsam::GaussianFactorGraph &factors) {
            for (const auto &factor : factors)
                if (factor != nullptr && !std::all_of(factor->begin(), factor->end(), isPose))
                    return false;
            return true;
        }

        /** A factor without rows: what a clique passes up when its rows were all used for its own variables. It holds no numbers. */
        bool isEmptyJacobianFactor(const gtsam::GaussianFactor &factor) {
            const auto *jacobianFactor = dynamic_cast<const gtsam::JacobianFactor *>(&factor);
            return jacobianFactor != nullptr && jacobianFactor->rows() == 0;
        }

        bool hasKey(const Dimensions &dimensions, gtsam::Key key) {
            return std::binary_search(dimensions.begin(), dimensions.end(), std::make_pair(key, Eigen::Index(0)),
                                      [](const auto &first, const auto &second) { return first.first < second.first; });
        }

        /**
         * @return the dimension of every variable of the factors, or nothing when two factors give one variable two dimensions.
         * A factor without rows adds none and contradicts none; when only such factors name a variable there is nothing either,
         * and the clique goes to GTSAM's elimination.
         */
        std::optional<Dimensions> findDimensions(const gtsam::GaussianFactorGraph &factors) {
            Dimensions dimensions;
            dimensions.reserve(4 * factors.size());
            for (const auto &factor : factors)
                if (factor != nullptr && !isEmptyJacobianFactor(*factor))
                    for (auto key = factor->begin(); key != factor->end(); ++key)
                        dimensions.emplace_back(*key, static_cast<Eigen::Index>(factor->getDim(key)));
            std::sort(dimensions.begin(), dimensions.end());
            dimensions.erase(std::unique(dimensions.begin(), dimensions.end()), dimensions.end());
            // What is left twice has two dimensions.
            if (std::adjacent_find(dimensions.begin(), dimensions.end(),
                                   [](const auto &first, const auto &second) { return first.first == second.first; }) != dimensions.end())
                return std::nullopt;

            for (const auto &factor : factors)
                if (factor != nullptr && isEmptyJacobianFactor(*factor))
                    for (const gtsam::Key key : *factor)
                        if (!hasKey(dimensions, key))
                            return std::nullopt;
            return dimensions;
        }

        /**
         * @return the variables that are not eliminated: the poses and then the others, each by key. Nothing when a frontal key is
         * given twice or is not a variable of the factors, which GTSAM's elimination reports.
         */
        std::optional<gtsam::KeyVector> orderSeparatorKeys(const Dimensions &dimensions, const gtsam::Ordering &frontalKeys) {
            gtsam::KeyVector sortedFrontalKeys(frontalKeys.begin(), frontalKeys.end());
            std::sort(sortedFrontalKeys.begin(), sortedFrontalKeys.end());
            if (std::adjacent_find(sortedFrontalKeys.begin(), sortedFrontalKeys.end()) != sortedFrontalKeys.end())
                return std::nullopt;
            for (const gtsam::Key key : frontalKeys)
                if (!hasKey(dimensions, key))
                    return std::nullopt;

            gtsam::KeyVector separatorKeys;
            for (const bool shouldTakePoses : {true, false})
                for (const auto &[key, dimension] : dimensions)
                    if (isPose(key) == shouldTakePoses && !std::binary_search(sortedFrontalKeys.begin(), sortedFrontalKeys.end(), key))
                        separatorKeys.push_back(key);
            return separatorKeys;
        }

        Eigen::Index findDimension(const Dimensions &dimensions, gtsam::Key key) {
            return std::lower_bound(dimensions.begin(), dimensions.end(), std::make_pair(key, Eigen::Index(0)))->second;
        }

        Eigen::Index sumDimensions(const gtsam::KeyVector &keys, const Dimensions &dimensions) {
            Eigen::Index sum = 0;
            for (const gtsam::Key key : keys)
                sum += findDimension(dimensions, key);
            return sum;
        }

        /**
         * GTSAM's QR elimination with the separator's variables in the given order instead of the order of their keys: the factors
         * stacked into one matrix, its QR factorization, and its first rows split off as the conditional, as gtsam::EliminateQR does
         * after it has ordered the columns.
         */
        EliminationResult eliminateInColumnOrder(const gtsam::GaussianFactorGraph &factors, const gtsam::Ordering &frontalKeys,
                                                 const gtsam::KeyVector &separatorKeys) {
            gtsam::Ordering columnKeys(frontalKeys);
            columnKeys.insert(columnKeys.end(), separatorKeys.begin(), separatorKeys.end());
            const auto stackedFactor = std::make_shared<gtsam::JacobianFactor>(factors, columnKeys);

            gtsam::Matrix &matrix = stackedFactor->matrixObject().matrix();
            if (stackedFactor->get_model() != nullptr) {
                stackedFactor->get_model() = stackedFactor->get_model()->QR(matrix);
            } else {
                gtsam::inplace_QR(matrix);
                stackedFactor->get_model() = gtsam::noiseModel::Unit::Create(static_cast<size_t>(std::min(matrix.rows(), matrix.cols() - 1)));
            }
            const auto conditional = stackedFactor->splitConditional(frontalKeys.size());
            return {conditional, stackedFactor};
        }

        bool hasRepeatedKey(const gtsam::JacobianFactor &factor) {
            gtsam::KeyVector keys = factor.keys();
            std::sort(keys.begin(), keys.end());
            return std::adjacent_find(keys.begin(), keys.end()) != keys.end();
        }

        bool hasConstrainedRow(const gtsam::JacobianFactor &factor) {
            const gtsam::SharedDiagonal &noise = factor.get_model();
            return noise != nullptr && !noise->isUnit() && (noise->isConstrained() || (noise->sigmas().array() == 0).any());
        }

        /**
         * @return the factors with rows as Jacobian factors, or nothing when one is of another kind, has a row without noise,
         * which is a constraint and is not whitened like the others, or has a variable twice
         */
        std::optional<JacobianFactors> castToJacobianFactors(const gtsam::GaussianFactorGraph &factors) {
            JacobianFactors jacobianFactors;
            jacobianFactors.reserve(factors.size());
            for (const auto &factor : factors) {
                if (factor == nullptr || isEmptyJacobianFactor(*factor))
                    continue;
                const auto jacobianFactor = std::dynamic_pointer_cast<gtsam::JacobianFactor>(factor);
                if (jacobianFactor == nullptr || hasConstrainedRow(*jacobianFactor) || hasRepeatedKey(*jacobianFactor))
                    return std::nullopt;
                jacobianFactors.push_back(jacobianFactor);
            }
            return jacobianFactors;
        }

        /**
         * @return whether every entry below the diagonal is zero. A value that is not a number is not zero, so a matrix with one
         * there is not taken for a triangle.
         */
        bool isUpperTriangular(const gtsam::JacobianFactor::constABlock &matrix) {
            for (Eigen::Index column = 0; column + 1 < matrix.rows() && column < matrix.cols(); column++)
                if (!(matrix.col(column).tail(matrix.rows() - column - 1).array() == 0.0).all())
                    return false;
            return true;
        }

        /**
         * @return whether the factor is a square upper triangle with unit noise, as a clique passes up when it had enough rows, and
         * large enough to be worth keeping
         */
        bool isLargeTriangle(const gtsam::JacobianFactor &factor) {
            const bool hasUnitNoise = factor.get_model() == nullptr || factor.get_model()->isUnit();
            const Eigen::Index rows = static_cast<Eigen::Index>(factor.rows());
            return hasUnitNoise && rows >= MINIMUM_TRIANGLE_ROWS && rows + 1 == static_cast<Eigen::Index>(factor.cols())
                   && isUpperTriangular(factor.getA());
        }

        /**
         * @return the first of the Jacobian factors with the most rows, so the choice depends on the factors alone, or nothing
         * when no factor is one
         */
        const gtsam::JacobianFactor *findFactorWithMostRows(const gtsam::GaussianFactorGraph &factors) {
            const gtsam::JacobianFactor *largestFactor = nullptr;
            for (const auto &factor : factors) {
                const auto *jacobianFactor = dynamic_cast<const gtsam::JacobianFactor *>(factor.get());
                if (jacobianFactor != nullptr && (largestFactor == nullptr || jacobianFactor->rows() > largestFactor->rows()))
                    largestFactor = jacobianFactor;
            }
            return largestFactor;
        }

        /**
         * @return the frontal keys in the order they are eliminated in: as asked for, except that the variables of the triangular
         * factor which are not poses come last, in the triangle's order, so the triangle can stay as it is. When a pose follows
         * another variable the order asked for is kept: the poses must stay the first of their clique in the order asked for,
         * since the smoother removes them from it.
         */
        gtsam::KeyVector orderFrontalKeys(const gtsam::Ordering &frontalKeys, const gtsam::KeyVector &triangleKeys) {
            const auto firstOther = std::find_if_not(frontalKeys.begin(), frontalKeys.end(), isPose);
            if (std::any_of(firstOther, frontalKeys.end(), isPose))
                return gtsam::KeyVector(frontalKeys.begin(), frontalKeys.end());

            const std::set<gtsam::Key> triangleKeySet(triangleKeys.begin(), triangleKeys.end());
            const std::set<gtsam::Key> movedKeySet(firstOther, frontalKeys.end());
            gtsam::KeyVector orderedKeys;
            for (const gtsam::Key key : frontalKeys)
                if (isPose(key) || triangleKeySet.count(key) == 0)
                    orderedKeys.push_back(key);
            for (const gtsam::Key key : triangleKeys)
                if (movedKeySet.count(key) > 0)
                    orderedKeys.push_back(key);
            return orderedKeys;
        }

        /**
         * @return every variable in the order of its columns: the frontal keys, the separator's variables that are new to the
         * triangular factor, and then the triangular factor's own, in its order
         */
        gtsam::KeyVector orderColumnKeys(const gtsam::Ordering &frontalKeys, const gtsam::KeyVector &separatorKeys,
                                         const gtsam::KeyVector &triangleKeys) {
            const std::set<gtsam::Key> frontalKeySet(frontalKeys.begin(), frontalKeys.end());
            const std::set<gtsam::Key> triangleKeySet(triangleKeys.begin(), triangleKeys.end());
            gtsam::KeyVector columnKeys = orderFrontalKeys(frontalKeys, triangleKeys);
            for (const gtsam::Key key : separatorKeys)
                if (triangleKeySet.count(key) == 0)
                    columnKeys.push_back(key);
            for (const gtsam::Key key : triangleKeys)
                if (frontalKeySet.count(key) == 0)
                    columnKeys.push_back(key);
            return columnKeys;
        }

        /**
         * @return how many of the triangular factor's last variables are also the last columns, in the same order: the part of
         * the triangle that stays as it is
         */
        size_t countSharedLastKeys(const gtsam::KeyVector &triangleKeys, const gtsam::KeyVector &columnKeys) {
            size_t count = 0;
            while (count < triangleKeys.size() && count < columnKeys.size()
                   && triangleKeys[triangleKeys.size() - 1 - count] == columnKeys[columnKeys.size() - 1 - count])
                count++;
            return count;
        }

        /**
         * @return each variable's first column
         */
        IndexByKey findFirstColumns(const gtsam::KeyVector &columnKeys, const Dimensions &dimensions) {
            IndexByKey firstColumnOfKey;
            Eigen::Index column = 0;
            for (const gtsam::Key key : columnKeys) {
                firstColumnOfKey[key] = column;
                column += findDimension(dimensions, key);
            }
            return firstColumnOfKey;
        }

        /**
         * @return the first of the columns of the factor's variables
         */
        Eigen::Index findFirstColumn(const gtsam::JacobianFactor &factor, const IndexByKey &firstColumnOfKey) {
            Eigen::Index firstColumn = firstColumnOfKey.at(factor.front());
            for (const gtsam::Key key : factor)
                firstColumn = std::min(firstColumn, firstColumnOfKey.at(key));
            return firstColumn;
        }

        /**
         * Sorts the factors other than the triangular one by whether they have a variable in the first columns, the ones outside
         * the triangle's kept part.
         */
        OtherFactors splitOtherFactors(const JacobianFactors &factors, size_t triangularFactorIndex, const IndexByKey &firstColumnOfKey,
                                       Eigen::Index activeColumnCount) {
            OtherFactors otherFactors;
            for (size_t i = 0; i < factors.size(); i++) {
                if (i == triangularFactorIndex)
                    continue;
                const Eigen::Index firstColumn = findFirstColumn(*factors[i], firstColumnOfKey);
                if (firstColumn < activeColumnCount)
                    otherFactors.active.push_back(factors[i]);
                else
                    otherFactors.onTriangleAlone.emplace_back(firstColumn - activeColumnCount, factors[i]);
            }
            // Stable, so factors that start at the same column keep the order they came in, and the result depends on nothing else.
            std::stable_sort(otherFactors.onTriangleAlone.begin(), otherFactors.onTriangleAlone.end(),
                             [](const auto &first, const auto &second) { return first.first < second.first; });
            return otherFactors;
        }

        /**
         * Writes rows of a factor, whitened, into the destination, each variable's block at its column less the column offset and
         * the right-hand side in the last column.
         */
        void copyWhitenedRows(const gtsam::JacobianFactor &factor, Eigen::Index firstRow, Eigen::Index rowCount, const IndexByKey &firstColumnOfKey,
                              Eigen::Index columnOffset, Eigen::Ref<gtsam::Matrix> destination, Eigen::Index destinationRow) {
            for (auto key = factor.begin(); key != factor.end(); ++key) {
                const Eigen::Index dimension = static_cast<Eigen::Index>(factor.getDim(key));
                destination.block(destinationRow, firstColumnOfKey.at(*key) - columnOffset, rowCount, dimension) =
                        factor.getA(key).middleRows(firstRow, rowCount);
            }
            destination.col(destination.cols() - 1).segment(destinationRow, rowCount) = factor.getb().segment(firstRow, rowCount);
            if (factor.get_model() != nullptr && !factor.get_model()->isUnit()) {
                const gtsam::Vector weights = factor.get_model()->invsigmas().segment(firstRow, rowCount);
                destination.middleRows(destinationRow, rowCount).array().colwise() *= weights.array();
            }
        }

        /**
         * Makes the first columns upper triangular with Householder reflections, applied to the other columns too, as the first
         * steps of a QR factorization of the whole matrix would. The matrix has at least as many rows as those columns. Below
         * their diagonal the columns are left holding the reflections, which are not part of the result.
         */
        void factorizeFirstColumns(gtsam::Matrix &matrix, Eigen::Index columnCount) {
            if (columnCount == 0)
                return;
            Eigen::Ref<gtsam::Matrix> columns = matrix.leftCols(columnCount);
            const Eigen::HouseholderQR<Eigen::Ref<gtsam::Matrix>> factorization(columns);
            matrix.rightCols(matrix.cols() - columnCount).applyOnTheLeft(factorization.householderQ().adjoint());
        }

        /**
         * Reflects a panel of the triangle's columns: for each column, the Householder reflection that zeroes the rows' entries
         * in it against the triangle's diagonal entry, applied to the panel's later columns.
         *
         * @param reflections    set to the reflections' vectors, the part of each in the rows (its entry in the triangle is 1)
         * @param blockFactor    set to the upper triangular T of the compact WY form of the panel's reflections together
         */
        void reflectPanel(Eigen::Ref<gtsam::Matrix> triangle, Eigen::Ref<gtsam::Matrix> rows, Eigen::Index panelStart, Eigen::Index panelWidth,
                          Eigen::Ref<gtsam::Matrix> reflections, Eigen::Ref<gtsam::Matrix> blockFactor) {
            blockFactor.setZero();
            for (Eigen::Index i = 0; i < panelWidth; i++) {
                const Eigen::Index column = panelStart + i;
                const double diagonalEntry = triangle(column, column);
                const double squaredNormBelow = rows.col(column).squaredNorm();
                // Nothing to zero, by the measure Eigen's own Householder reflection uses.
                if (squaredNormBelow <= std::numeric_limits<double>::min()) {
                    reflections.col(i).setZero();
                    continue;
                }
                const double norm = std::sqrt(diagonalEntry * diagonalEntry + squaredNormBelow);
                const double newDiagonalEntry = diagonalEntry >= 0 ? -norm : norm;
                const double scale = (newDiagonalEntry - diagonalEntry) / newDiagonalEntry;
                reflections.col(i) = rows.col(column) / (diagonalEntry - newDiagonalEntry);
                triangle(column, column) = newDiagonalEntry;

                const Eigen::Index laterColumnCount = panelWidth - i - 1;
                const Eigen::RowVectorXd products =
                        scale * (triangle.row(column).segment(column + 1, laterColumnCount)
                                 + reflections.col(i).transpose() * rows.middleCols(column + 1, laterColumnCount));
                triangle.row(column).segment(column + 1, laterColumnCount) -= products;
                rows.middleCols(column + 1, laterColumnCount).noalias() -= reflections.col(i) * products;

                blockFactor(i, i) = scale;
                const gtsam::Vector overlaps = reflections.leftCols(i).transpose() * reflections.col(i);
                blockFactor.col(i).head(i).noalias() = -scale * (blockFactor.topLeftCorner(i, i) * overlaps);
            }
        }

        /**
         * Folds rows into an upper triangle: the QR factorization of the triangle with the rows below it, without redoing the
         * triangle. Each of the triangle's columns takes one Householder reflection, of its diagonal entry with the rows' entries
         * in that column; no other row of the triangle is touched. The reflections of a panel of columns are applied to the
         * columns after the panel together, as matrix products (the compact WY form, Q = I - V T V^T), which is what makes it fast.
         *
         * @param triangle            the triangle with its right-hand side as the last column; it becomes the result
         * @param rows                the rows to fold, with as many columns as the triangle. They are overwritten.
         * @param firstColumnOfRow    each row's first column that is not zero, or one before it, in ascending order. A row is left
         *                            out before the panel of its first column, which is what keeps rows on single variables cheap.
         */
        void foldRowsIntoTriangle(Eigen::Ref<gtsam::Matrix> triangle, gtsam::Matrix &rows, const std::vector<Eigen::Index> &firstColumnOfRow) {
            gtsam::Matrix reflections(rows.rows(), PANEL_COLUMNS);
            gtsam::Matrix blockFactor(PANEL_COLUMNS, PANEL_COLUMNS);
            gtsam::Matrix products, scaledProducts;
            Eigen::Index joinedRowCount = 0;
            for (Eigen::Index panelStart = 0; panelStart < triangle.rows(); panelStart += PANEL_COLUMNS) {
                const Eigen::Index panelWidth = std::min(PANEL_COLUMNS, triangle.rows() - panelStart);
                const Eigen::Index panelEnd = panelStart + panelWidth;
                while (joinedRowCount < rows.rows() && firstColumnOfRow[static_cast<size_t>(joinedRowCount)] < panelEnd)
                    joinedRowCount++;
                if (joinedRowCount == 0)
                    continue;

                auto panelReflections = reflections.topLeftCorner(joinedRowCount, panelWidth);
                auto panelFactor = blockFactor.topLeftCorner(panelWidth, panelWidth);
                reflectPanel(triangle, rows.topRows(joinedRowCount), panelStart, panelWidth, panelReflections, panelFactor);

                const Eigen::Index followingColumnCount = triangle.cols() - panelEnd;
                auto followingTriangle = triangle.block(panelStart, panelEnd, panelWidth, followingColumnCount);
                auto followingRows = rows.block(0, panelEnd, joinedRowCount, followingColumnCount);
                products = followingTriangle;
                products.noalias() += panelReflections.transpose() * followingRows;
                scaledProducts.noalias() = panelFactor.transpose() * products;
                followingTriangle -= scaledProducts;
                followingRows.noalias() -= panelReflections * scaledProducts;
            }
        }

        /**
         * The rows that are folded into the triangle: what the first columns' factorization left of the active rows, and then the
         * factors on the triangle's variables alone.
         *
         * @param activeRows      the active rows after the factorization of their first columns
         * @param firstColumnOfRow    set to each row's first column that may not be zero
         * @return the rows in the triangle's columns
         */
        gtsam::Matrix collectRowsToFold(const gtsam::Matrix &activeRows, Eigen::Index activeColumnCount, const OtherFactors &otherFactors,
                                        const IndexByKey &firstColumnOfKey, std::vector<Eigen::Index> &firstColumnOfRow) {
            const Eigen::Index remainingRowCount = activeRows.rows() - activeColumnCount;
            Eigen::Index rowCount = remainingRowCount;
            for (const auto &[firstColumn, factor] : otherFactors.onTriangleAlone)
                rowCount += static_cast<Eigen::Index>(factor->rows());

            gtsam::Matrix rowsToFold = gtsam::Matrix::Zero(rowCount, activeRows.cols() - activeColumnCount);
            rowsToFold.topRows(remainingRowCount) = activeRows.bottomRightCorner(remainingRowCount, rowsToFold.cols());
            firstColumnOfRow.assign(static_cast<size_t>(remainingRowCount), 0);
            Eigen::Index row = remainingRowCount;
            for (const auto &[firstColumn, factor] : otherFactors.onTriangleAlone) {
                const Eigen::Index factorRowCount = static_cast<Eigen::Index>(factor->rows());
                copyWhitenedRows(*factor, 0, factorRowCount, firstColumnOfKey, activeColumnCount, rowsToFold, row);
                firstColumnOfRow.insert(firstColumnOfRow.end(), static_cast<size_t>(factorRowCount), firstColumn);
                row += factorRowCount;
            }
            return rowsToFold;
        }

        /**
         * @return the active rows: the triangular factor's rows above the kept triangle, and the factors with a variable outside
         * it, in all the columns
         */
        gtsam::Matrix collectActiveRows(const gtsam::JacobianFactor &triangularFactor, Eigen::Index triangleFirstRow,
                                        const OtherFactors &otherFactors, const IndexByKey &firstColumnOfKey, Eigen::Index columnCount) {
            Eigen::Index rowCount = triangleFirstRow;
            for (const auto &factor : otherFactors.active)
                rowCount += static_cast<Eigen::Index>(factor->rows());

            gtsam::Matrix activeRows = gtsam::Matrix::Zero(rowCount, columnCount + 1);
            copyWhitenedRows(triangularFactor, 0, triangleFirstRow, firstColumnOfKey, 0, activeRows, 0);
            Eigen::Index row = triangleFirstRow;
            for (const auto &factor : otherFactors.active) {
                const Eigen::Index factorRowCount = static_cast<Eigen::Index>(factor->rows());
                copyWhitenedRows(*factor, 0, factorRowCount, firstColumnOfKey, 0, activeRows, row);
                row += factorRowCount;
            }
            return activeRows;
        }

        gtsam::SharedDiagonal createUnitNoise(Eigen::Index rowCount) {
            if (rowCount == 0)
                return gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector::Zero(0));
            return gtsam::noiseModel::Unit::Create(static_cast<size_t>(rowCount));
        }

        /**
         * Splits the triangular matrix of the whole clique, with its right-hand side, into the conditional, its first rows, and the
         * factor on the separator, the rest.
         */
        EliminationResult splitEliminatedMatrix(const gtsam::Matrix &eliminatedMatrix, const gtsam::KeyVector &columnKeys, size_t frontalKeyCount,
                                                const Dimensions &dimensions) {
            std::vector<Eigen::Index> columnDimensions;
            for (const gtsam::Key key : columnKeys)
                columnDimensions.push_back(findDimension(dimensions, key));
            const std::vector<Eigen::Index> separatorDimensions(columnDimensions.begin() + static_cast<std::ptrdiff_t>(frontalKeyCount),
                                                                columnDimensions.end());
            const gtsam::KeyVector separatorKeys(columnKeys.begin() + static_cast<std::ptrdiff_t>(frontalKeyCount), columnKeys.end());
            const Eigen::Index separatorDimension = sumDimensions(separatorKeys, dimensions);
            const Eigen::Index frontalDimension = eliminatedMatrix.rows() - separatorDimension;

            gtsam::VerticalBlockMatrix conditionalMatrix(columnDimensions, frontalDimension, true);
            conditionalMatrix.matrix() = eliminatedMatrix.topRows(frontalDimension);
            gtsam::VerticalBlockMatrix separatorMatrix(separatorDimensions, separatorDimension, true);
            separatorMatrix.matrix() = eliminatedMatrix.bottomRightCorner(separatorDimension, separatorDimension + 1);

            const auto conditional = std::make_shared<gtsam::GaussianConditional>(columnKeys, frontalKeyCount, std::move(conditionalMatrix),
                                                                                  createUnitNoise(frontalDimension));
            const auto separatorFactor = std::make_shared<gtsam::JacobianFactor>(separatorKeys, std::move(separatorMatrix),
                                                                                 createUnitNoise(separatorDimension));
            return {conditional, separatorFactor};
        }

        std::optional<EliminationResult> foldOntoTriangularFactor(const gtsam::GaussianFactorGraph &factors, const gtsam::Ordering &frontalKeys,
                                                                  const Dimensions &dimensions, const gtsam::KeyVector &separatorKeys) {
            // The triangle is looked for first, since most cliques have none and need nothing else done.
            const gtsam::JacobianFactor *largestFactor = findFactorWithMostRows(factors);
            if (largestFactor == nullptr || !isLargeTriangle(*largestFactor) || frontalKeys.empty())
                return std::nullopt;
            const std::optional<JacobianFactors> jacobianFactors = castToJacobianFactors(factors);
            if (!jacobianFactors.has_value())
                return std::nullopt;
            const size_t triangularFactorIndex = static_cast<size_t>(
                    std::find_if(jacobianFactors->begin(), jacobianFactors->end(),
                                 [largestFactor](const auto &factor) { return factor.get() == largestFactor; })
                    - jacobianFactors->begin());
            const gtsam::JacobianFactor &triangularFactor = *largestFactor;

            const gtsam::KeyVector columnKeys = orderColumnKeys(frontalKeys, separatorKeys, triangularFactor.keys());
            const size_t keptKeyCount = countSharedLastKeys(triangularFactor.keys(), columnKeys);
            const gtsam::KeyVector keptKeys(triangularFactor.keys().end() - static_cast<std::ptrdiff_t>(keptKeyCount), triangularFactor.keys().end());
            const Eigen::Index triangleSize = sumDimensions(keptKeys, dimensions);
            const Eigen::Index columnCount = sumDimensions(columnKeys, dimensions);
            const Eigen::Index activeColumnCount = columnCount - triangleSize;
            const Eigen::Index triangleFirstRow = static_cast<Eigen::Index>(triangularFactor.rows()) - triangleSize;
            if (triangleSize < MINIMUM_TRIANGLE_ROWS)
                return std::nullopt;

            const IndexByKey firstColumnOfKey = findFirstColumns(columnKeys, dimensions);
            const OtherFactors otherFactors = splitOtherFactors(*jacobianFactors, triangularFactorIndex, firstColumnOfKey, activeColumnCount);
            gtsam::Matrix activeRows = collectActiveRows(triangularFactor, triangleFirstRow, otherFactors, firstColumnOfKey, columnCount);
            // With fewer rows than columns the active part does not come out as a triangle. GTSAM's elimination handles that.
            if (activeRows.rows() < activeColumnCount)
                return std::nullopt;
            factorizeFirstColumns(activeRows, activeColumnCount);

            gtsam::Matrix eliminatedMatrix(columnCount, columnCount + 1);
            eliminatedMatrix.topRows(activeColumnCount) = activeRows.topRows(activeColumnCount);
            eliminatedMatrix.bottomLeftCorner(triangleSize, activeColumnCount).setZero();
            eliminatedMatrix.topLeftCorner(activeColumnCount, activeColumnCount).triangularView<Eigen::StrictlyLower>().setZero();
            eliminatedMatrix.bottomRightCorner(triangleSize, triangleSize + 1) =
                    triangularFactor.matrixObject().full().bottomRightCorner(triangleSize, triangleSize + 1);
            std::vector<Eigen::Index> firstColumnOfRow;
            gtsam::Matrix rowsToFold = collectRowsToFold(activeRows, activeColumnCount, otherFactors, firstColumnOfKey, firstColumnOfRow);
            foldRowsIntoTriangle(eliminatedMatrix.bottomRightCorner(triangleSize, triangleSize + 1), rowsToFold, firstColumnOfRow);

            return splitEliminatedMatrix(eliminatedMatrix, columnKeys, frontalKeys.size(), dimensions);
        }
    }

    EliminationResult eliminate(const gtsam::GaussianFactorGraph &factors, const gtsam::Ordering &frontalKeys) {
        // A clique of poses alone, as every clique of a match with a fixed map is, has nothing to keep and nothing to put first.
        if (hasPosesAlone(factors))
            return gtsam::EliminateQR(factors, frontalKeys);

        const std::optional<Dimensions> dimensions = findDimensions(factors);
        const std::optional<gtsam::KeyVector> separatorKeys =
                dimensions.has_value() ? orderSeparatorKeys(dimensions.value(), frontalKeys) : std::nullopt;
        if (!separatorKeys.has_value())
            return gtsam::EliminateQR(factors, frontalKeys);

        const std::optional<EliminationResult> result =
                foldOntoTriangularFactor(factors, frontalKeys, dimensions.value(), separatorKeys.value());
        if (result.has_value())
            return result.value();

        // The poses come first only where it can pay: in a factor large enough for the clique above to keep. Everything else is
        // GTSAM's elimination as it is, so a graph without large cliques gives the results it always gave, bit for bit.
        const bool isInKeyOrder = std::is_sorted(separatorKeys->begin(), separatorKeys->end());
        if (isInKeyOrder || sumDimensions(separatorKeys.value(), dimensions.value()) < MINIMUM_TRIANGLE_ROWS)
            return gtsam::EliminateQR(factors, frontalKeys);
        return eliminateInColumnOrder(factors, frontalKeys, separatorKeys.value());
    }

    std::optional<EliminationResult> detail::eliminateOntoTriangularFactor(const gtsam::GaussianFactorGraph &factors,
                                                                           const gtsam::Ordering &frontalKeys) {
        const std::optional<Dimensions> dimensions = findDimensions(factors);
        const std::optional<gtsam::KeyVector> separatorKeys =
                dimensions.has_value() ? orderSeparatorKeys(dimensions.value(), frontalKeys) : std::nullopt;
        if (!separatorKeys.has_value())
            return std::nullopt;
        return foldOntoTriangularFactor(factors, frontalKeys, dimensions.value(), separatorKeys.value());
    }
}
