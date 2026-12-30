# The changes to GTSAM's sources. There are two:
#
# 1. For memory, in gtsam/linear/JacobianFactor.cpp. When JacobianFactor::splitConditional eliminates a block, GTSAM gives the conditional
#    a copy of the whole working matrix, although it uses only the first rows, and the remaining factor keeps all of it too. The smoother
#    holds one such pair per clique, so learning the whole field took about three times the memory. Here each part keeps only the rows
#    and columns it uses. The numbers in them are the same bits.
# 2. For speed, in gtsam/nonlinear/ISAM2Params.h. iSAM2 chooses its dense elimination from two of GTSAM's own. Here its parameters can
#    also hold another one, which the smoother sets to the library's (core/src/TriangularElimination.cpp). Without one set, iSAM2 is
#    unchanged.
#
# It runs after the sources are there and before they are built. Each changed file is made again from a copy of the file as GTSAM
# released it, which is kept next to it (<file>.gtsamlocalizer-original), so a source folder that an older or a newer version of this
# file changed gets exactly the changes below, and nothing is written when it already has them. The copy is checked against the
# release's hash, and every text to change must be there exactly once: with another version of GTSAM, or a file something else
# changed, the configuration stops before anything is written.

set(gtsamlocalizer_patch_count 0)

# Reads a file with every line ending as a line feed, so a folder one operating system wrote can be read by another.
function(gtsamlocalizer_read_source path result)
    file(READ "${path}" source)
    string(REPLACE "\r\n" "\n" source "${source}")
    set(${result} "${source}" PARENT_SCOPE)
endfunction()

# gtsamlocalizer_prepare_patch(<file, from GTSAM's folder> <SHA-256 of the released file> [<text to change> <text in its place>]...)
# reads the released file and makes its changed content, without writing anything yet.
function(gtsamlocalizer_prepare_patch relative_path released_hash)
    set(patched_file "${gtsam_SOURCE_DIR}/${relative_path}")
    set(released_file "${patched_file}.gtsamlocalizer-original")

    if(EXISTS "${released_file}")
        gtsamlocalizer_read_source("${released_file}" released_source)
    else()
        # The first run, or a folder that a version of this file without the copies changed: its changes are taken back.
        gtsamlocalizer_read_source("${patched_file}" released_source)
        set(index 2)
        while(index LESS ARGC)
            math(EXPR next_index "${index} + 1")
            string(REPLACE "${ARGV${next_index}}" "${ARGV${index}}" released_source "${released_source}")
            math(EXPR index "${index} + 2")
        endwhile()
    endif()
    string(SHA256 found_hash "${released_source}")
    if(NOT found_hash STREQUAL released_hash)
        message(FATAL_ERROR "cmake/PatchGTSAM.cmake does not fit ${patched_file}: it is not the file of the GTSAM release this "
                "library builds with, nor that file with this library's own changes. Put the release's "
                "sources in ${gtsam_SOURCE_DIR} again (a folder CMake downloaded can be deleted, and is "
                "downloaded again), or update the hashes and texts in cmake/PatchGTSAM.cmake to the new release.")
    endif()

    set(patched_source "${released_source}")
    set(index 2)
    while(index LESS ARGC)
        math(EXPR next_index "${index} + 1")
        # The arguments are read one by one, not as a list: the texts hold semicolons, which would split a list.
        set(original "${ARGV${index}}")
        set(replacement "${ARGV${next_index}}")
        string(FIND "${patched_source}" "${original}" first_position)
        string(FIND "${patched_source}" "${original}" last_position REVERSE)
        if(first_position EQUAL -1 OR NOT first_position EQUAL last_position)
            message(FATAL_ERROR "cmake/PatchGTSAM.cmake does not fit this version of GTSAM: a text to change is not once in ${patched_file}")
        endif()
        string(REPLACE "${original}" "${replacement}" patched_source "${patched_source}")
        math(EXPR index "${index} + 2")
    endwhile()

    set(gtsamlocalizer_patch_${gtsamlocalizer_patch_count}_file "${patched_file}" PARENT_SCOPE)
    set(gtsamlocalizer_patch_${gtsamlocalizer_patch_count}_released_source "${released_source}" PARENT_SCOPE)
    set(gtsamlocalizer_patch_${gtsamlocalizer_patch_count}_patched_source "${patched_source}" PARENT_SCOPE)
    math(EXPR patch_count "${gtsamlocalizer_patch_count} + 1")
    set(gtsamlocalizer_patch_count ${patch_count} PARENT_SCOPE)
endfunction()

gtsamlocalizer_prepare_patch(gtsam/linear/JacobianFactor.cpp a5f4724e09050460fb1538e6f651a7834df63ea2886a66195b8ce1b1bae3bef6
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
]=]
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

gtsamlocalizer_prepare_patch(gtsam/nonlinear/ISAM2Params.h b5219e4d9833c790e461d416d9030f2b8cc66b5cf486d6634caa08252d9fc675
[=[  GaussianFactorGraph::Eliminate getEliminationFunction() const {
    return factorization == CHOLESKY
]=]
[=[  // Changed by GTSAMLocalizer: a dense elimination function of the caller's own. When set, iSAM2 uses it instead of the one
  // of `factorization`.
  GaussianFactorGraph::Eliminate eliminationFunction;

  GaussianFactorGraph::Eliminate getEliminationFunction() const {
    if (eliminationFunction) return eliminationFunction;
    return factorization == CHOLESKY
]=])

# Everything fits, so the files are written: the copy of the released file where there is none yet, and the changed file where it differs.
set(gtsamlocalizer_patch_index 0)
while(gtsamlocalizer_patch_index LESS gtsamlocalizer_patch_count)
    set(gtsamlocalizer_patched_file "${gtsamlocalizer_patch_${gtsamlocalizer_patch_index}_file}")
    if(NOT EXISTS "${gtsamlocalizer_patched_file}.gtsamlocalizer-original")
        # Under another name first, so a configuration that is interrupted does not leave half a copy.
        file(WRITE "${gtsamlocalizer_patched_file}.gtsamlocalizer-new" "${gtsamlocalizer_patch_${gtsamlocalizer_patch_index}_released_source}")
        file(RENAME "${gtsamlocalizer_patched_file}.gtsamlocalizer-new" "${gtsamlocalizer_patched_file}.gtsamlocalizer-original")
    endif()
    gtsamlocalizer_read_source("${gtsamlocalizer_patched_file}" gtsamlocalizer_current_source)
    if(NOT gtsamlocalizer_current_source STREQUAL "${gtsamlocalizer_patch_${gtsamlocalizer_patch_index}_patched_source}")
        file(WRITE "${gtsamlocalizer_patched_file}" "${gtsamlocalizer_patch_${gtsamlocalizer_patch_index}_patched_source}")
        message(STATUS "Changed GTSAM: ${gtsamlocalizer_patched_file}")
    endif()
    math(EXPR gtsamlocalizer_patch_index "${gtsamlocalizer_patch_index} + 1")
endwhile()
