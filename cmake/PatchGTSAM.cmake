# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

# One change to GTSAM's sources, for memory. When JacobianFactor::splitConditional eliminates a block, GTSAM gives the conditional a copy of
# the whole working matrix, although it uses only the first rows, and the remaining factor keeps all of it too. The smoother holds one such
# pair per clique, so learning the whole field took about three times the memory. Here each part keeps only the rows and columns it uses.
# The numbers in them, and so every result, are the same bits.
#
# It runs after the sources are there and before they are built, and changes nothing the second time.

set(gtsamlocalizer_patched_file "${gtsam_SOURCE_DIR}/gtsam/linear/JacobianFactor.cpp")
file(READ "${gtsamlocalizer_patched_file}" gtsamlocalizer_source)

string(FIND "${gtsamlocalizer_source}" "VerticalBlockMatrix remainingAb" gtsamlocalizer_patch_position)
if(gtsamlocalizer_patch_position EQUAL -1)
    function(gtsamlocalizer_replace_once original replacement)
        string(FIND "${gtsamlocalizer_source}" "${original}" first_position)
        string(FIND "${gtsamlocalizer_source}" "${original}" last_position REVERSE)
        if(first_position EQUAL -1 OR NOT first_position EQUAL last_position)
            message(FATAL_ERROR "cmake/PatchGTSAM.cmake does not fit this version of GTSAM: the text to change is not once in "
                    "${gtsamlocalizer_patched_file}")
        endif()
        string(REPLACE "${original}" "${replacement}" patched_source "${gtsamlocalizer_source}")
        set(gtsamlocalizer_source "${patched_source}" PARENT_SCOPE)
    endfunction()

    gtsamlocalizer_replace_once(
"  GaussianConditional::shared_ptr conditional =
      std::make_shared<GaussianConditional>(Base::keys_, nrFrontals, Ab_,
                                            conditionalNoiseModel);
"
"  // Changed by GTSAMLocalizer: a copy of the used rows only.
  VerticalBlockMatrix conditionalAb = VerticalBlockMatrix::LikeActiveViewOf(Ab_);
  conditionalAb.full() = Ab_.full();
  GaussianConditional::shared_ptr conditional =
      std::make_shared<GaussianConditional>(Base::keys_, nrFrontals, std::move(conditionalAb),
                                            conditionalNoiseModel);
")
    gtsamlocalizer_replace_once(
"  Ab_.firstBlock() += nrFrontals;

  // Take lower-right block of Ab to get the new factor
"
"  Ab_.firstBlock() += nrFrontals;
  // Changed by GTSAMLocalizer: the used rows and columns only.
  VerticalBlockMatrix remainingAb = VerticalBlockMatrix::LikeActiveViewOf(Ab_);
  remainingAb.full() = Ab_.full();
  Ab_ = std::move(remainingAb);

  // Take lower-right block of Ab to get the new factor
")
    file(WRITE "${gtsamlocalizer_patched_file}" "${gtsamlocalizer_source}")
    message(STATUS "Patched GTSAM: cliques keep only the part of the working matrix they use")
endif()
