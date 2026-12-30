#include "LargeStack.h"

#include <exception>
#include <iostream>
#include <string>

#if defined(_WIN32)
#include <process.h>
#include <windows.h>
#else
#include <pthread.h>
#endif

namespace gtsamlocalizer::tools {
    namespace {
        struct Call {
            const std::function<int()> &function;
            int exitCode = 1;
            std::exception_ptr exception;
        };

        /** Runs the call on the thread made for it. An exception must not leave that thread, so the call keeps it for the caller. */
        void run(Call &call) {
            try {
                call.exitCode = call.function();
            } catch (...) {
                call.exception = std::current_exception();
            }
        }

        int getExitCode(const Call &call) {
            if (call.exception)
                std::rethrow_exception(call.exception);
            return call.exitCode;
        }

        int runOnCallingThread(const std::function<int()> &function, const std::string &advice) {
            std::cerr << "warning: no thread with a large stack could be started, so a long log may overflow the stack" << advice << std::endl;
            return function();
        }
    }

    int runOnLargeStack(const std::function<int()> &function) {
        Call call{function};
#if defined(_WIN32)
        const auto start = [](void *argument) -> unsigned {
            run(*static_cast<Call *>(argument));
            return 0;
        };
        const uintptr_t thread = _beginthreadex(nullptr, static_cast<unsigned>(LARGE_STACK_BYTES), start, &call,
                                                STACK_SIZE_PARAM_IS_A_RESERVATION, nullptr);
        if (thread == 0)
            return runOnCallingThread(function, "");
        WaitForSingleObject(reinterpret_cast<HANDLE>(thread), INFINITE);
        CloseHandle(reinterpret_cast<HANDLE>(thread));
        return getExitCode(call);
#else
        pthread_attr_t attributes;
        pthread_attr_init(&attributes);
        const int stackError = pthread_attr_setstacksize(&attributes, LARGE_STACK_BYTES);
        pthread_t thread;
        const int createError = stackError != 0 ? stackError : pthread_create(&thread, &attributes, [](void *argument) -> void * {
            run(*static_cast<Call *>(argument));
            return nullptr;
        }, &call);
        pthread_attr_destroy(&attributes);
        if (createError != 0)
            return runOnCallingThread(function, " (error " + std::to_string(createError) +
                                                "); raise the shell's limit (ulimit -s unlimited) if it does");
        pthread_join(thread, nullptr);
        return getExitCode(call);
#endif
    }
}
