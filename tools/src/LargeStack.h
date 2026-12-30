#pragma once

#include <cstddef>
#include <functional>

namespace gtsamlocalizer::tools {
    /**
     * The solves recurse through GTSAM's elimination trees, as deep as a log is long, so a long log needs a far larger stack than a
     * thread's usual one. This much is only reserved: it costs nothing until a solve uses it.
     */
    constexpr std::size_t LARGE_STACK_BYTES = 512 * 1024 * 1024;

    /**
     * Runs a function on a thread with a stack of LARGE_STACK_BYTES and waits for it. If no such thread can be started, it runs on the
     * calling thread instead, after a warning on standard error: a stack overflow there would end the process with no message.
     *
     * @param function the work, returning an exit code; what it throws is thrown to the caller
     * @return the function's exit code
     */
    int runOnLargeStack(const std::function<int()> &function);
}
