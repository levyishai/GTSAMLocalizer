# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

# The program that runs the simulated scenarios the documentation shows: the animations' runs (see docs/media/scripts/README.md) and the
# benchmark's logs (docs/results/performance.md). It uses the tools' test scenarios, so it is built with the tests, and it is not shipped.
add_executable(gtsamlocalizer_docs_runs DocsRuns.cpp)
target_include_directories(gtsamlocalizer_docs_runs PRIVATE ../test)
target_link_libraries(gtsamlocalizer_docs_runs PRIVATE gtsamlocalizer_tools gtsamlocalizer_simulator)
# The calibration's solves need a large stack, as the calibrator has (see ../CMakeLists.txt).
if(MSVC)
    target_link_options(gtsamlocalizer_docs_runs PRIVATE /STACK:536870912)
elseif(WIN32)
    target_link_options(gtsamlocalizer_docs_runs PRIVATE -Wl,--stack,536870912)
endif()
