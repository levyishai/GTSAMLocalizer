#include "LargeStack.h"

#if defined(_WIN32)
#include <process.h>
#include <windows.h>
#else
#include <pthread.h>
#endif

namespace gtsamlocalizer::tools {
    namespace {
        struct Call {
            const std::function<int()> *function;
            int exitCode;
        };
    }

    int runOnLargeStack(const std::function<int()> &function, std::string &warning) {
        Call call{&function, 1};
#if defined(_WIN32)
        const auto start = [](void *argument) -> unsigned {
            Call *running = static_cast<Call *>(argument);
            running->exitCode = (*running->function)();
            return 0;
        };
        const uintptr_t thread = _beginthreadex(nullptr, static_cast<unsigned>(LARGE_STACK_BYTES), start, &call,
                                                STACK_SIZE_PARAM_IS_A_RESERVATION, nullptr);
        if (thread == 0) {
            warning = "no thread with a large stack could be started, so a long log may overflow the stack";
            return function();
        }
        WaitForSingleObject(reinterpret_cast<HANDLE>(thread), INFINITE);
        CloseHandle(reinterpret_cast<HANDLE>(thread));
        return call.exitCode;
#else
        pthread_attr_t attributes;
        pthread_attr_init(&attributes);
        const int stackError = pthread_attr_setstacksize(&attributes, LARGE_STACK_BYTES);
        pthread_t thread;
        const int createError = stackError != 0 ? stackError : pthread_create(&thread, &attributes, [](void *argument) -> void * {
            Call *running = static_cast<Call *>(argument);
            running->exitCode = (*running->function)();
            return nullptr;
        }, &call);
        pthread_attr_destroy(&attributes);
        if (createError != 0) {
            warning = "no thread with a large stack could be started (error " + std::to_string(createError) +
                      "), so a long log may overflow the stack; raise the shell's limit (ulimit -s unlimited) if it does";
            return function();
        }
        pthread_join(thread, nullptr);
        return call.exitCode;
#endif
    }
}
