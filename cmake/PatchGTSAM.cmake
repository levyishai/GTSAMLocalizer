# Patches to GTSAM 4.3.0 sources applied after FetchContent downloads them and before they are compiled.
# Every patch is idempotent: re-running CMake configure on an already-patched tree makes no changes.
#
# 1. JacobianFactor::splitConditional (memory): GTSAM gives the conditional a copy of the whole working matrix although it uses
#    only the first rows, and the remaining factor keeps all of it too. Here each part keeps only the rows and columns it uses.
# 2. EliminateQR (speed + memory): when a clique combines a large already-upper-triangular cachedFactor_ with a small set of new
#    factors, preserve the cached factor's trailing key order and fold only the small active/residual rows into the upper-triangular
#    tail via exact Householder reflectors, avoiding dense O(n^3) QR over the existing triangle.
# 3. ISAM2::recalculate (peak memory): release the old Bayes tree, orphans, and affectedBayesNet before recalculateBatch() builds
#    the replacement tree so peak RAM never holds two full trees simultaneously.
# 4. ISAM2::addVariables / removeVariables (memory + speed): skip inserting/erasing Dogleg-only VectorValues (deltaNewton_, RgProd_)
#    when running in Gauss-Newton mode.

function(gtsamlocalizer_replace_once file_var file_path original replacement)
    set(src "${${file_var}}")
    string(FIND "${src}" "${original}" first_position)
    string(FIND "${src}" "${original}" last_position REVERSE)
    if(first_position EQUAL -1 OR NOT first_position EQUAL last_position)
        message(FATAL_ERROR "cmake/PatchGTSAM.cmake does not fit this version of GTSAM: the text to change is not once in "
                "${file_path}")
    endif()
    string(REPLACE "${original}" "${replacement}" patched_source "${src}")
    set(${file_var} "${patched_source}" PARENT_SCOPE)
endfunction()

# --- Patch 1 & 2: gtsam/linear/JacobianFactor.cpp ---
set(gtsamlocalizer_jf_file "${gtsam_SOURCE_DIR}/gtsam/linear/JacobianFactor.cpp")
file(READ "${gtsamlocalizer_jf_file}" gtsamlocalizer_jf_source)
set(gtsamlocalizer_jf_modified FALSE)

string(FIND "${gtsamlocalizer_jf_source}" "VerticalBlockMatrix remainingAb" gtsamlocalizer_split_pos)
if(gtsamlocalizer_split_pos EQUAL -1)
    gtsamlocalizer_replace_once(gtsamlocalizer_jf_source "${gtsamlocalizer_jf_file}"
[=[  GaussianConditional::shared_ptr conditional =
      std::make_shared<GaussianConditional>(Base::keys_, nrFrontals, Ab_,
                                            conditionalNoiseModel);
]=]
[=[  // Changed by GTSAMLocalizer: a copy of the used rows only.
  VerticalBlockMatrix conditionalAb = VerticalBlockMatrix::LikeActiveViewOf(Ab_);
  conditionalAb.full() = Ab_.full();
  GaussianConditional::shared_ptr conditional =
      std::make_shared<GaussianConditional>(Base::keys_, nrFrontals, std::move(conditionalAb),
                                            conditionalNoiseModel);
]=])
    gtsamlocalizer_replace_once(gtsamlocalizer_jf_source "${gtsamlocalizer_jf_file}"
[=[  Ab_.firstBlock() += nrFrontals;

  // Take lower-right block of Ab to get the new factor
]=]
[=[  Ab_.firstBlock() += nrFrontals;
  // Changed by GTSAMLocalizer: the used rows and columns only.
  VerticalBlockMatrix remainingAb = VerticalBlockMatrix::LikeActiveViewOf(Ab_);
  remainingAb.full() = Ab_.full();
  Ab_ = std::move(remainingAb);

  // Take lower-right block of Ab to get the new factor
]=])
    set(gtsamlocalizer_jf_modified TRUE)
    message(STATUS "Patched GTSAM: cliques keep only the part of the working matrix they use")
endif()

string(FIND "${gtsamlocalizer_jf_source}" "tryStructuredEliminateQR" gtsamlocalizer_qr_pos)
if(gtsamlocalizer_qr_pos EQUAL -1)
    gtsamlocalizer_replace_once(gtsamlocalizer_jf_source "${gtsamlocalizer_jf_file}"
[=[#include <array>
#include <cassert>
#include <cmath>
]=]
[=[#include <Eigen/Householder>

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
]=])
    gtsamlocalizer_replace_once(gtsamlocalizer_jf_source "${gtsamlocalizer_jf_file}"
[=[/* ************************************************************************* */
std::pair<GaussianConditional::shared_ptr, JacobianFactor::shared_ptr>
EliminateQR(const GaussianFactorGraph& factors, const Ordering& keys) {
  gttic(EliminateQR);
  // Combine and sort variable blocks in elimination order
  JacobianFactor::shared_ptr jointFactor;
  try {
    jointFactor = std::make_shared<JacobianFactor>(factors, keys);
  } catch (std::invalid_argument&) {
]=]
[=[/* ************************************************************************* */
namespace {

// Changed by GTSAMLocalizer: exact structured QR when combining an already
// upper-triangular unit-noise factor (typically a child clique's cachedFactor_)
// with a smaller set of additional factors.
bool isUpperTriangularBlock(const Eigen::Ref<const Matrix>& A) {
  const DenseIndex rows = A.rows();
  const DenseIndex cols = A.cols();
  if (rows > cols) return false;
  const double* const data = A.data();
  const DenseIndex stride = A.outerStride();
  for (DenseIndex j = 0; j + 1 < rows; ++j) {
    const double* const col = data + j * stride + (j + 1);
    const DenseIndex len = rows - j - 1;
    uint64_t acc = 0;
    for (DenseIndex i = 0; i < len; ++i) {
      uint64_t bits;
      std::memcpy(&bits, col + i, sizeof(bits));
      acc |= (bits & 0x7FFFFFFFFFFFFFFFULL);
    }
    if (acc != 0) return false;
  }
  return true;
}

template <typename T>
const T* flatMapFind(const std::vector<std::pair<Key, T>>& m, Key k) {
  auto it = std::lower_bound(
      m.begin(), m.end(), k,
      [](const std::pair<Key, T>& p, Key key) { return p.first < key; });
  if (it != m.end() && it->first == k) return &it->second;
  return nullptr;
}

// Folds r rows W (r x (nTail + 1)) into an already upper-triangular block
// bigTail (tailRows x (nTail + 1)) via exact Householder reflectors (unblocked
// for very small r, blocked Compact-WY Level-3 BLAS GEMM for larger r),
// exploiting pre-sorted leading zeros in W rows.
void foldRowsIntoUpperTriangular(
    const Eigen::Ref<const Matrix>& bigTail, Eigen::Ref<Matrix> W,
    const std::vector<DenseIndex>& rowFirstCol,
    Eigen::Ref<Matrix> R_out) {
  const DenseIndex tailRows = bigTail.rows();
  const DenseIndex nTail = bigTail.cols() - 1;
  const DenseIndex r = W.rows();
  const DenseIndex tailOutRows = R_out.rows();

  const double* const srcBase = bigTail.data();
  const DenseIndex srcStride = bigTail.outerStride();
  double* const dstBase = R_out.data();
  const DenseIndex dstStride = R_out.outerStride();
  for (DenseIndex k = 0; k <= nTail; ++k) {
    const DenseIndex copyRows = (k < tailRows) ? (k + 1) : tailRows;
    double* const dstCol = dstBase + k * dstStride;
    std::memcpy(dstCol, srcBase + k * srcStride,
                static_cast<size_t>(copyRows) * sizeof(double));
    if (copyRows < tailOutRows) {
      std::memset(dstCol + copyRows, 0,
                  static_cast<size_t>(tailOutRows - copyRows) * sizeof(double));
    }
  }
  if (r == 0) return;

  const DenseIndex wStride = W.outerStride();

  if (r <= 8) {
    DenseIndex colActiveR = 0;
    double vSmall[8];
    for (DenseIndex k = 0; k < tailRows; ++k) {
      while (colActiveR < r &&
             rowFirstCol[static_cast<size_t>(colActiveR)] <= k) {
        ++colActiveR;
      }
      if (colActiveR == 0) continue;
      double* const wCol = W.data() + k * wStride;
      Eigen::Map<Vector> wVec(wCol, colActiveR);
      const double tailSqNorm = wVec.squaredNorm();
      if (tailSqNorm == 0.0) continue;
      const double x0 = R_out(k, k);
      double beta;
      if (tailSqNorm > 1e-280 && tailSqNorm < 1e280 && std::abs(x0) < 1e140) {
        beta = std::sqrt(x0 * x0 + tailSqNorm);
      } else {
        const double scale =
            std::max(std::abs(x0), wVec.cwiseAbs().maxCoeff());
        const double invScale = 1.0 / scale;
        const double sx0 = x0 * invScale;
        const double sTail = (wVec * invScale).squaredNorm();
        beta = scale * std::sqrt(sx0 * sx0 + sTail);
      }
      const double signedBeta = (x0 <= 0.0) ? beta : -beta;
      const double v0 = x0 - signedBeta;
      const double invV0 = 1.0 / v0;
      const double tau = -v0 / signedBeta;
      R_out(k, k) = signedBeta;
      Eigen::Map<Vector> vVec(vSmall, colActiveR);
      vVec.noalias() = wVec * invV0;
      wVec.setZero();
      for (DenseIndex k2 = k + 1; k2 <= nTail; ++k2) {
        Eigen::Map<Vector> wVec2(W.data() + k2 * wStride, colActiveR);
        const double s = tau * (R_out(k, k2) + vVec.dot(wVec2));
        R_out(k, k2) -= s;
        wVec2.noalias() -= s * vVec;
      }
    }
  } else {
    const DenseIndex blockSize = (r <= 24) ? 12 : 16;
    thread_local std::vector<double> V_raw;
    thread_local std::vector<double> T_raw;
    thread_local std::vector<double> Y_raw;
    thread_local std::vector<double> Z_raw;
    thread_local std::vector<double> vtv_raw;
    if (V_raw.size() < static_cast<size_t>(r * blockSize))
      V_raw.resize(static_cast<size_t>(r * blockSize));
    if (T_raw.size() < static_cast<size_t>(blockSize * blockSize))
      T_raw.resize(static_cast<size_t>(blockSize * blockSize));
    if (Y_raw.size() < static_cast<size_t>(blockSize * (nTail + 1)))
      Y_raw.resize(static_cast<size_t>(blockSize * (nTail + 1)));
    if (Z_raw.size() < static_cast<size_t>(blockSize * (nTail + 1)))
      Z_raw.resize(static_cast<size_t>(blockSize * (nTail + 1)));
    if (vtv_raw.size() < static_cast<size_t>(blockSize))
      vtv_raw.resize(static_cast<size_t>(blockSize));

    DenseIndex blockActiveR = 0;
    DenseIndex colActiveR = 0;
    for (DenseIndex b = 0; b < tailRows; b += blockSize) {
      const DenseIndex bs = std::min<DenseIndex>(blockSize, tailRows - b);
      const DenseIndex bEnd = b + bs;
      while (blockActiveR < r &&
             rowFirstCol[static_cast<size_t>(blockActiveR)] < bEnd) {
        ++blockActiveR;
      }
      if (blockActiveR == 0) continue;

      bool anyNonZero = false;
      Eigen::Map<Matrix> Vb(V_raw.data(), blockActiveR, bs);
      Eigen::Map<Matrix> Tb(T_raw.data(), bs, bs);
      Eigen::Map<Vector> vtv(vtv_raw.data(), bs);
      Tb.setZero();

      for (DenseIndex j = 0; j < bs; ++j) {
        const DenseIndex k = b + j;
        while (colActiveR < blockActiveR &&
               rowFirstCol[static_cast<size_t>(colActiveR)] <= k) {
          ++colActiveR;
        }
        if (colActiveR == 0) {
          Tb(j, j) = 0.0;
          Vb.col(j).setZero();
          continue;
        }
        double* const wCol = W.data() + k * wStride;
        Eigen::Map<Vector> wVec(wCol, colActiveR);
        const double tailSqNorm = wVec.squaredNorm();
        if (tailSqNorm == 0.0) {
          Tb(j, j) = 0.0;
          Vb.col(j).setZero();
          continue;
        }
        anyNonZero = true;
        const double x0 = R_out(k, k);
        double beta;
        if (tailSqNorm > 1e-280 && tailSqNorm < 1e280 && std::abs(x0) < 1e140) {
          beta = std::sqrt(x0 * x0 + tailSqNorm);
        } else {
          const double scale =
              std::max(std::abs(x0), wVec.cwiseAbs().maxCoeff());
          const double invScale = 1.0 / scale;
          const double sx0 = x0 * invScale;
          const double sTail = (wVec * invScale).squaredNorm();
          beta = scale * std::sqrt(sx0 * sx0 + sTail);
        }
        const double signedBeta = (x0 <= 0.0) ? beta : -beta;
        const double v0 = x0 - signedBeta;
        const double invV0 = 1.0 / v0;
        const double tauj = -v0 / signedBeta;
        R_out(k, k) = signedBeta;
        Tb(j, j) = tauj;

        auto vjHead = Vb.col(j).head(colActiveR);
        vjHead.noalias() = wVec * invV0;
        wVec.setZero();
        if (colActiveR < blockActiveR) {
          Vb.col(j).segment(colActiveR, blockActiveR - colActiveR).setZero();
        }

        for (DenseIndex k2 = k + 1; k2 < bEnd; ++k2) {
          Eigen::Map<Vector> wVec2(W.data() + k2 * wStride, colActiveR);
          const double s = tauj * (R_out(k, k2) + vjHead.dot(wVec2));
          R_out(k, k2) -= s;
          wVec2.noalias() -= s * vjHead;
        }

        if (j > 0) {
          vtv.head(j).noalias() =
              (-tauj) * (Vb.topLeftCorner(colActiveR, j).transpose() * vjHead);
          Tb.col(j).head(j).noalias() =
              Tb.topLeftCorner(j, j).triangularView<Eigen::Upper>() *
              vtv.head(j);
        }
      }

      const DenseIndex remCols = (nTail + 1) - bEnd;
      if (anyNonZero && remCols > 0) {
        auto R_panel = R_out.block(b, bEnd, bs, remCols);
        auto W_rem = W.block(0, bEnd, blockActiveR, remCols);
        Eigen::Map<Matrix> Yb(Y_raw.data(), bs, remCols);
        Eigen::Map<Matrix> Zb(Z_raw.data(), bs, remCols);
        Yb = R_panel;
        Yb.noalias() += Vb.transpose() * W_rem;
        Zb.noalias() = Tb.transpose().triangularView<Eigen::Lower>() * Yb;
        R_panel.noalias() -= Zb;
        W_rem.noalias() -= Vb * Zb;
      }
    }
  }

  const DenseIndex extraRows = tailOutRows - tailRows;
  if (extraRows > 0) {
    Matrix wRem = W.rightCols(nTail - tailRows + 1);
    inplace_QR(wRem);
    R_out.block(tailRows, tailRows, extraRows, nTail - tailRows + 1) =
        wRem.topRows(extraRows);
  }
}

std::pair<GaussianConditional::shared_ptr, JacobianFactor::shared_ptr>
tryStructuredEliminateQR(const GaussianFactorGraph& factors,
                         const Ordering& keys) {
  FastVector<JacobianFactor::shared_ptr> jacobians =
      _convertOrCastToJacobians(factors);
  if (jacobians.empty()) return {};

  size_t bigIdx = 0;
  size_t maxRows = 0;
  for (size_t idx = 0; idx < jacobians.size(); ++idx) {
    const auto& f = jacobians[idx];
    if (f->rows() == 0) {
      if (f->isConstrained()) return {};
      continue;
    }
    if (f->cols() <= 1 || f->isConstrained()) return {};
    const auto& model = f->get_model();
    if (model && !model->isUnit()) {
      const Vector& sigmas = model->sigmasRef();
      if (!sigmas.allFinite() || (sigmas.array() < 1e-8).any()) return {};
    }
    if (f->rows() > maxRows) {
      maxRows = f->rows();
      bigIdx = idx;
    }
  }
  if (maxRows == 0) return {};

  const auto& F_big = jacobians[bigIdx];
  if (F_big->get_model() && !F_big->get_model()->isUnit()) return {};
  const DenseIndex mBig = static_cast<DenseIndex>(F_big->rows());
  const DenseIndex nBig = static_cast<DenseIndex>(F_big->cols()) - 1;
  if (mBig < 24 || nBig < 24 || mBig > nBig) return {};

  // Collect variable dimensions and F_big's block structure using flat sorted
  // thread_local vectors to avoid std::map node allocations.
  const size_t nBigKeys = F_big->size();
  thread_local std::vector<std::pair<Key, DenseIndex>> keyDimsVec;
  thread_local std::vector<std::pair<Key, size_t>> bigKeySlotVec;
  thread_local std::vector<DenseIndex> bigColOffsets;
  thread_local std::vector<DenseIndex> bigKeyDims;
  keyDimsVec.clear();
  bigKeySlotVec.clear();
  bigColOffsets.assign(nBigKeys + 1, 0);
  bigKeyDims.resize(nBigKeys);
  keyDimsVec.reserve(nBigKeys + 16);
  bigKeySlotVec.reserve(nBigKeys);
  for (size_t s = 0; s < nBigKeys; ++s) {
    const Key k = F_big->keys()[s];
    const DenseIndex d = F_big->getDim(F_big->begin() + s);
    keyDimsVec.emplace_back(k, d);
    bigKeySlotVec.emplace_back(k, s);
    bigKeyDims[s] = d;
    bigColOffsets[s + 1] = bigColOffsets[s] + d;
  }
  std::sort(bigKeySlotVec.begin(), bigKeySlotVec.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  for (size_t i = 1; i < bigKeySlotVec.size(); ++i) {
    if (bigKeySlotVec[i].first == bigKeySlotVec[i - 1].first) return {};
  }

  for (size_t idx = 0; idx < jacobians.size(); ++idx) {
    if (idx == bigIdx) continue;
    const auto& f = jacobians[idx];
    if (f->rows() == 0) continue;
    for (size_t s = 0; s < f->size(); ++s) {
      keyDimsVec.emplace_back(f->keys()[s], f->getDim(f->begin() + s));
    }
  }
  std::sort(keyDimsVec.begin(), keyDimsVec.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  {
    size_t write = 0;
    for (size_t i = 0; i < keyDimsVec.size(); ++i) {
      if (write > 0 && keyDimsVec[i].first == keyDimsVec[write - 1].first) {
        if (keyDimsVec[i].second != keyDimsVec[write - 1].second) return {};
      } else {
        keyDimsVec[write++] = keyDimsVec[i];
      }
    }
    keyDimsVec.resize(write);
  }
  for (size_t idx = 0; idx < jacobians.size(); ++idx) {
    const auto& f = jacobians[idx];
    if (f->rows() != 0) continue;
    for (Key k : f->keys()) {
      if (!flatMapFind(keyDimsVec, k)) return {};
    }
  }

  thread_local std::vector<std::pair<Key, size_t>> frontalPosVec;
  frontalPosVec.clear();
  frontalPosVec.reserve(keys.size());
  for (size_t i = 0; i < keys.size(); ++i) {
    if (!flatMapFind(keyDimsVec, keys[i])) return {};
    frontalPosVec.emplace_back(keys[i], i);
  }
  std::sort(frontalPosVec.begin(), frontalPosVec.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  for (size_t i = 1; i < frontalPosVec.size(); ++i) {
    if (frontalPosVec[i].first == frontalPosVec[i - 1].first) return {};
  }

  // Order slots: (1) frontal keys in exact caller order, (2) separator keys not
  // in F_big (keys sharing a symbol prefix with frontal keys first so the next
  // eliminated key lands at column 0 of the cached factor), (3) remaining keys
  // of F_big in F_big's exact order.
  auto keyPrefix = [](Key k) -> unsigned char {
    return static_cast<unsigned char>(k >> 56);
  };
  bool frontalPrefixPresent[256] = {};
  for (Key k : keys) frontalPrefixPresent[keyPrefix(k)] = true;

  KeyVector uKeys;
  for (const auto& kv : keyDimsVec) {
    if (!flatMapFind(frontalPosVec, kv.first) &&
        !flatMapFind(bigKeySlotVec, kv.first)) {
      uKeys.push_back(kv.first);
    }
  }
  std::sort(uKeys.begin(), uKeys.end(), [&](Key a, Key b) {
    const bool aMatch = frontalPrefixPresent[keyPrefix(a)];
    const bool bMatch = frontalPrefixPresent[keyPrefix(b)];
    if (aMatch != bMatch) return aMatch;
    return a < b;
  });

  KeyVector finalKeys;
  finalKeys.reserve(keyDimsVec.size());
  // For a root clique (all keys are frontals, no separator), preserve the
  // leading prefix sharing keys[0]'s symbol type (e.g. poses) in exact caller
  // order, and align any trailing persistent-key block to F_big's order so
  // F_big's upper-triangular tail is preserved without dense re-factorization.
  if (keys.size() == keyDimsVec.size() && keys.size() >= 2) {
    const unsigned char leadPrefix = keyPrefix(keys[0]);
    size_t splitIdx = 1;
    while (splitIdx < keys.size() && keyPrefix(keys[splitIdx]) == leadPrefix) {
      ++splitIdx;
    }
    if (splitIdx < keys.size()) {
      for (size_t i = 0; i < splitIdx; ++i) finalKeys.push_back(keys[i]);
      thread_local std::vector<Key> suffixSorted;
      suffixSorted.assign(keys.begin() + splitIdx, keys.end());
      std::sort(suffixSorted.begin(), suffixSorted.end());
      for (size_t i = splitIdx; i < keys.size(); ++i) {
        if (!flatMapFind(bigKeySlotVec, keys[i]))
          finalKeys.push_back(keys[i]);
      }
      for (size_t s = 0; s < nBigKeys; ++s) {
        const Key k = F_big->keys()[s];
        if (std::binary_search(suffixSorted.begin(), suffixSorted.end(), k))
          finalKeys.push_back(k);
      }
    }
  }
  if (finalKeys.empty()) {
    for (Key k : keys) finalKeys.push_back(k);
    for (Key k : uKeys) finalKeys.push_back(k);
    for (size_t s = 0; s < nBigKeys; ++s) {
      const Key k = F_big->keys()[s];
      if (!flatMapFind(frontalPosVec, k)) finalKeys.push_back(k);
    }
  }

  std::vector<DenseIndex> finalKeyDims;
  finalKeyDims.reserve(finalKeys.size());
  thread_local std::vector<std::pair<Key, DenseIndex>> finalColOffsetVec;
  finalColOffsetVec.clear();
  finalColOffsetVec.reserve(finalKeys.size());
  DenseIndex totalCols = 0;
  DenseIndex frontalDim = 0;
  for (size_t i = 0; i < finalKeys.size(); ++i) {
    const DenseIndex d = *flatMapFind(keyDimsVec, finalKeys[i]);
    finalColOffsetVec.emplace_back(finalKeys[i], totalCols);
    finalKeyDims.push_back(d);
    totalCols += d;
    if (i < keys.size()) frontalDim += d;
  }
  std::sort(finalColOffsetVec.begin(), finalColOffsetVec.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  // Longest contiguous suffix of F_big's keys that matches the suffix of finalKeys.
  size_t matchCount = 0;
  const size_t nFinalKeys = finalKeys.size();
  while (matchCount < nBigKeys && matchCount < nFinalKeys &&
         F_big->keys()[nBigKeys - 1 - matchCount] ==
             finalKeys[nFinalKeys - 1 - matchCount]) {
    ++matchCount;
  }
  if (matchCount == 0) return {};

  const size_t tailBigKeyStart = nBigKeys - matchCount;
  const DenseIndex tailStartInBig = bigColOffsets[tailBigKeyStart];
  const DenseIndex topRows = std::min<DenseIndex>(mBig, tailStartInBig);
  const DenseIndex tailRows = mBig - topRows;
  const DenseIndex nTail = nBig - tailStartInBig;
  const DenseIndex nActive = totalCols - nTail;

  // Partition non-F_big factors into those touching active columns (< nActive)
  // and those whose keys lie entirely in the tail (>= nActive). Tail-only
  // factors bypass Stage 1 Householder QR completely and go straight to W,
  // pre-sorted by their first tail column so foldRowsIntoUpperTriangular needs
  // zero scanning or row permutation.
  thread_local std::vector<uint8_t> factorIsTailOnly;
  thread_local std::vector<std::pair<DenseIndex, size_t>> tailOnlyFactors;
  factorIsTailOnly.assign(jacobians.size(), 0);
  tailOnlyFactors.clear();
  DenseIndex mOtherActive = 0;
  DenseIndex mOtherTail = 0;
  for (size_t idx = 0; idx < jacobians.size(); ++idx) {
    if (idx == bigIdx) continue;
    const auto& f = jacobians[idx];
    const DenseIndex fRows = static_cast<DenseIndex>(f->rows());
    if (fRows == 0) continue;
    bool tailOnly = true;
    DenseIndex minTailCol = nTail;
    for (size_t s = 0; s < f->size(); ++s) {
      const DenseIndex col = *flatMapFind(finalColOffsetVec, f->keys()[s]);
      if (col < nActive) {
        tailOnly = false;
        break;
      }
      if (col - nActive < minTailCol) minTailCol = col - nActive;
    }
    if (tailOnly) {
      factorIsTailOnly[idx] = 1;
      tailOnlyFactors.emplace_back(minTailCol, idx);
      mOtherTail += fRows;
    } else {
      mOtherActive += fRows;
    }
  }
  std::sort(tailOnlyFactors.begin(), tailOnlyFactors.end());

  const DenseIndex mTop = topRows + mOtherActive;
  const DenseIndex totalRows = mTop + mOtherTail + tailRows;

  if (tailRows < 16) return {};
  if (totalRows < frontalDim) return {};
  if (frontalDim > nActive && mTop < nActive) return {};
  if (frontalDim <= nActive && mTop < frontalDim) return {};

  const DenseIndex rTop = (mTop > nActive) ? (mTop - nActive) : 0;
  const DenseIndex r = rTop + mOtherTail;
  if (r > 2 * tailRows) return {};
  if (!isUpperTriangularBlock(F_big->getA())) return {};

  const auto& constBig = *F_big;
  const auto bigFull = constBig.matrixObject().full();
  const Eigen::Ref<const Matrix> bigTailBlock =
      bigFull.block(topRows, tailStartInBig, tailRows, nTail + 1);

  // Stage 1: assemble only the small active matrix (topRows + mOtherActive rows)
  // and reduce its first k1 = min(mTop, nActive) columns via exact Householder QR.
  thread_local std::vector<double> topRaw;
  thread_local std::vector<double> wsRaw;
  if (mTop > 0) {
    const size_t topElems =
        static_cast<size_t>(mTop) * static_cast<size_t>(totalCols + 1);
    if (topRaw.size() < topElems) topRaw.resize(topElems);
    std::memset(topRaw.data(), 0, topElems * sizeof(double));
    Eigen::Map<Matrix> Top(topRaw.data(), mTop, totalCols + 1);
    if (topRows > 0) {
      for (size_t s = 0; s < nBigKeys; ++s) {
        const DenseIndex dstCol =
            *flatMapFind(finalColOffsetVec, F_big->keys()[s]);
        Top.block(0, dstCol, topRows, bigKeyDims[s]) =
            F_big->getA(F_big->begin() + s).topRows(topRows);
      }
      Top.col(totalCols).head(topRows) = F_big->getb().head(topRows);
    }
    DenseIndex rowCursor = topRows;
    for (size_t idx = 0; idx < jacobians.size(); ++idx) {
      if (idx == bigIdx || factorIsTailOnly[idx]) continue;
      const auto& f = jacobians[idx];
      const DenseIndex fRows = static_cast<DenseIndex>(f->rows());
      if (fRows == 0) continue;
      for (size_t s = 0; s < f->size(); ++s) {
        const DenseIndex dstCol =
            *flatMapFind(finalColOffsetVec, f->keys()[s]);
        Top.block(rowCursor, dstCol, fRows, f->getDim(f->begin() + s)) =
            f->getA(f->begin() + s);
      }
      Top.col(totalCols).segment(rowCursor, fRows) = f->getb();
      if (f->get_model() && !f->get_model()->isUnit()) {
        Top.middleRows(rowCursor, fRows).array().colwise() *=
            f->get_model()->invsigmas().array();
      }
      rowCursor += fRows;
    }

    const DenseIndex k1 = std::min(mTop, nActive);
    if (k1 > 0) {
      if (wsRaw.size() < static_cast<size_t>(totalCols + 1))
        wsRaw.resize(static_cast<size_t>(totalCols + 1));
      for (DenseIndex j = 0; j < k1; ++j) {
        const DenseIndex remRows = mTop - j;
        if (remRows > 1) {
          double tau = 0.0, beta = 0.0;
          Top.col(j).tail(remRows).makeHouseholderInPlace(tau, beta);
          Top(j, j) = beta;
          Top.bottomRightCorner(remRows, totalCols + 1 - (j + 1))
              .applyHouseholderOnTheLeft(Top.col(j).tail(remRows - 1), tau,
                                         wsRaw.data());
          Top.col(j).tail(remRows - 1).setZero();
        }
      }
    }
  }

  // Stage 2: fold the r residual rows into bigTailBlock and populate compact
  // conditionalAb and remainingAb directly.
  const DenseIndex topKeep = std::min(mTop, nActive);
  const DenseIndex tailOutRows = std::min<DenseIndex>(tailRows + r, nTail);
  const DenseIndex maxRank = topKeep + tailOutRows;
  const DenseIndex remainingRows = maxRank - frontalDim;

  VerticalBlockMatrix conditionalAb(finalKeyDims, frontalDim, true);
  Matrix& condMat = conditionalAb.matrix();

  std::vector<DenseIndex> remKeyDims(finalKeyDims.begin() + keys.size(),
                                     finalKeyDims.end());
  VerticalBlockMatrix remainingAb(remKeyDims, remainingRows, true);
  Matrix& remMat = remainingAb.matrix();

  thread_local std::vector<double> wRaw;
  thread_local std::vector<DenseIndex> rowFirstCol;
  double emptyDummy = 0.0;
  if (r > 0) {
    const size_t wElems =
        static_cast<size_t>(r) * static_cast<size_t>(nTail + 1);
    if (wRaw.size() < wElems) wRaw.resize(wElems);
    std::memset(wRaw.data(), 0, wElems * sizeof(double));
    rowFirstCol.assign(static_cast<size_t>(r), 0);
    Eigen::Map<Matrix> W(wRaw.data(), r, nTail + 1);
    if (rTop > 0) {
      Eigen::Map<const Matrix> Top(topRaw.data(), mTop, totalCols + 1);
      W.topRows(rTop) = Top.block(nActive, nActive, rTop, nTail + 1);
    }
    DenseIndex wCursor = rTop;
    for (const auto& [minTailCol, idx] : tailOnlyFactors) {
      const auto& f = jacobians[idx];
      const DenseIndex fRows = static_cast<DenseIndex>(f->rows());
      for (size_t s = 0; s < f->size(); ++s) {
        const DenseIndex dstCol =
            *flatMapFind(finalColOffsetVec, f->keys()[s]) - nActive;
        W.block(wCursor, dstCol, fRows, f->getDim(f->begin() + s)) =
            f->getA(f->begin() + s);
      }
      W.col(nTail).segment(wCursor, fRows) = f->getb();
      if (f->get_model() && !f->get_model()->isUnit()) {
        W.middleRows(wCursor, fRows).array().colwise() *=
            f->get_model()->invsigmas().array();
      }
      for (DenseIndex i = 0; i < fRows; ++i) {
        rowFirstCol[static_cast<size_t>(wCursor + i)] = minTailCol;
      }
      wCursor += fRows;
    }
  } else {
    rowFirstCol.clear();
  }
  Eigen::Map<Matrix> Wmap(r > 0 ? wRaw.data() : &emptyDummy, r,
                          r > 0 ? (nTail + 1) : 0);

  if (frontalDim <= nActive) {
    if (frontalDim > 0) {
      Eigen::Map<const Matrix> Top(topRaw.data(), mTop, totalCols + 1);
      condMat = Top.topRows(frontalDim);
    }
    const DenseIndex topRem = topKeep - frontalDim;
    if (topRem > 0) {
      Eigen::Map<const Matrix> Top(topRaw.data(), mTop, totalCols + 1);
      remMat.topRows(topRem) =
          Top.block(frontalDim, frontalDim, topRem, totalCols + 1 - frontalDim);
    }
    const DenseIndex remLeftCols = nActive - frontalDim;
    if (remLeftCols > 0) {
      remMat.block(topRem, 0, tailOutRows, remLeftCols).setZero();
    }
    foldRowsIntoUpperTriangular(
        bigTailBlock, Wmap, rowFirstCol,
        remMat.block(topRem, remLeftCols, tailOutRows, nTail + 1));
  } else {
    if (nActive > 0) {
      Eigen::Map<const Matrix> Top(topRaw.data(), mTop, totalCols + 1);
      condMat.topRows(nActive) = Top.topRows(nActive);
      condMat.block(nActive, 0, frontalDim - nActive, nActive).setZero();
    }
    const DenseIndex condTailRows = frontalDim - nActive;
    if (remainingRows == 0) {
      foldRowsIntoUpperTriangular(
          bigTailBlock, Wmap, rowFirstCol,
          condMat.block(nActive, nActive, condTailRows, nTail + 1));
    } else {
      Matrix tailOut(tailOutRows, nTail + 1);
      foldRowsIntoUpperTriangular(bigTailBlock, Wmap, rowFirstCol, tailOut);
      condMat.block(nActive, nActive, condTailRows, nTail + 1) =
          tailOut.topRows(condTailRows);
      remMat = tailOut.block(condTailRows, condTailRows, remainingRows,
                             nTail + 1 - condTailRows);
    }
  }

  SharedDiagonal condModel = frontalDim > 0
      ? SharedDiagonal(noiseModel::Unit::Create(frontalDim))
      : SharedDiagonal(noiseModel::Diagonal::Sigmas(Vector::Zero(0)));
  auto conditional = std::make_shared<GaussianConditional>(
      finalKeys, keys.size(), std::move(conditionalAb), condModel);

  KeyVector remKeys(finalKeys.begin() + keys.size(), finalKeys.end());
  SharedDiagonal remModel = remainingRows > 0
      ? SharedDiagonal(noiseModel::Unit::Create(remainingRows))
      : SharedDiagonal(noiseModel::Diagonal::Sigmas(Vector::Zero(0)));
  auto remainingFactor = std::make_shared<JacobianFactor>(
      remKeys, std::move(remainingAb), remModel);

  return std::make_pair(conditional, remainingFactor);
}

}  // namespace

/* ************************************************************************* */
std::pair<GaussianConditional::shared_ptr, JacobianFactor::shared_ptr>
EliminateQR(const GaussianFactorGraph& factors, const Ordering& keys) {
  gttic(EliminateQR);
  if (auto structured = tryStructuredEliminateQR(factors, keys);
      structured.first) {
    return structured;
  }
  // Combine and sort variable blocks in elimination order, placing separator
  // keys that share a symbol prefix with the frontals before other separator
  // keys so downstream structured QR finds the next frontal at column 0.
  JacobianFactor::shared_ptr jointFactor;
  try {
    const VariableSlots variableSlots(factors);
    Ordering fullOrdering(keys);
    bool frontalPrefixPresent[256] = {};
    std::vector<Key> sortedFrontals(keys.begin(), keys.end());
    std::sort(sortedFrontals.begin(), sortedFrontals.end());
    for (Key k : keys) {
      frontalPrefixPresent[static_cast<unsigned char>(k >> 56)] = true;
    }
    KeyVector sepKeys;
    sepKeys.reserve(variableSlots.size());
    for (const auto& slot : variableSlots) {
      if (!std::binary_search(sortedFrontals.begin(), sortedFrontals.end(),
                              slot.first))
        sepKeys.push_back(slot.first);
    }
    std::stable_sort(sepKeys.begin(), sepKeys.end(), [&](Key a, Key b) {
      return frontalPrefixPresent[static_cast<unsigned char>(a >> 56)] &&
             !frontalPrefixPresent[static_cast<unsigned char>(b >> 56)];
    });
    fullOrdering.insert(fullOrdering.end(), sepKeys.begin(), sepKeys.end());
    jointFactor =
        std::make_shared<JacobianFactor>(factors, fullOrdering, variableSlots);
  } catch (std::invalid_argument&) {
]=])
    set(gtsamlocalizer_jf_modified TRUE)
    message(STATUS "Patched GTSAM: EliminateQR exploits upper-triangular cached factors")
endif()

if(gtsamlocalizer_jf_modified)
    file(WRITE "${gtsamlocalizer_jf_file}" "${gtsamlocalizer_jf_source}")
endif()

# --- Patch 3 & 4: gtsam/nonlinear/ISAM2.cpp ---
set(gtsamlocalizer_isam2_file "${gtsam_SOURCE_DIR}/gtsam/nonlinear/ISAM2.cpp")
file(READ "${gtsamlocalizer_isam2_file}" gtsamlocalizer_isam2_source)
set(gtsamlocalizer_isam2_modified FALSE)

string(FIND "${gtsamlocalizer_isam2_source}" "Release the old Bayes tree before batch" gtsamlocalizer_batch_mem_pos)
if(gtsamlocalizer_batch_mem_pos EQUAL -1)
    gtsamlocalizer_replace_once(gtsamlocalizer_isam2_source "${gtsamlocalizer_isam2_file}"
[=[    if (affectedKeys.size() >= theta_.size() * kBatchThreshold) {
      // Do a batch step - reorder and relinearize all variables
      recalculateBatch(updateParams, &affectedKeysSet, result);
      result->batchReorderTriggered = true;
    } else {
]=]
[=[    if (affectedKeys.size() >= theta_.size() * kBatchThreshold) {
      // Changed by GTSAMLocalizer: Release the old Bayes tree before batch
      // elimination builds the new one so peak RAM does not hold two trees.
      affectedBayesNet.resize(0);
      orphans.clear();
      roots_.clear();
      nodes_.clear();
      // Do a batch step - reorder and relinearize all variables
      recalculateBatch(updateParams, &affectedKeysSet, result);
      result->batchReorderTriggered = true;
    } else {
]=])
    set(gtsamlocalizer_isam2_modified TRUE)
    message(STATUS "Patched GTSAM: ISAM2 releases old Bayes tree before batch rebuild")
endif()

string(FIND "${gtsamlocalizer_isam2_source}" "Skip Dogleg-only vectors" gtsamlocalizer_dogleg_pos)
if(gtsamlocalizer_dogleg_pos EQUAL -1)
    gtsamlocalizer_replace_once(gtsamlocalizer_isam2_source "${gtsamlocalizer_isam2_file}"
[=[  // Add zeros into the VectorValues
  delta_.insert(newTheta.zeroVectors());
  deltaNewton_.insert(newTheta.zeroVectors());
  RgProd_.insert(newTheta.zeroVectors());
]=]
[=[  // Add zeros into the VectorValues
  delta_.insert(newTheta.zeroVectors());
  // Changed by GTSAMLocalizer: Skip Dogleg-only vectors in Gauss-Newton mode.
  if (!std::holds_alternative<ISAM2GaussNewtonParams>(
          params_.optimizationParams)) {
    deltaNewton_.insert(newTheta.zeroVectors());
    RgProd_.insert(newTheta.zeroVectors());
  }
]=])
    gtsamlocalizer_replace_once(gtsamlocalizer_isam2_source "${gtsamlocalizer_isam2_file}"
[=[  for (Key key : unusedKeys) {
    delta_.erase(key);
    deltaNewton_.erase(key);
    RgProd_.erase(key);
]=]
[=[  const bool isGaussNewton = std::holds_alternative<ISAM2GaussNewtonParams>(
      params_.optimizationParams);
  for (Key key : unusedKeys) {
    delta_.erase(key);
    if (!isGaussNewton) {
      deltaNewton_.erase(key);
      RgProd_.erase(key);
    }
]=])
    set(gtsamlocalizer_isam2_modified TRUE)
    message(STATUS "Patched GTSAM: ISAM2 skips unused Dogleg vectors in Gauss-Newton mode")
endif()

if(gtsamlocalizer_isam2_modified)
    file(WRITE "${gtsamlocalizer_isam2_file}" "${gtsamlocalizer_isam2_source}")
endif()
