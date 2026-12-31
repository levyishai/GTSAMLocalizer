#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/simulator/Simulation.h"

#include <gtest/gtest.h>

#include <functional>

#if defined(_WIN32)
#include <process.h>
#include <windows.h>
#else
#include <pthread.h>
#endif

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::simulator;

namespace {
    /** Half of what GTSAMAsyncRunner gives its solver thread (SOLVER_STACK_BYTES). */
    constexpr unsigned STACK_BYTES = 1024 * 1024;

    void runOnSmallStack(std::function<void()> function) {
#if defined(_WIN32)
        const uintptr_t thread = _beginthreadex(nullptr, STACK_BYTES, [](void *argument) -> unsigned {
            (*static_cast<std::function<void()> *>(argument))();
            return 0;
        }, &function, STACK_SIZE_PARAM_IS_A_RESERVATION, nullptr);
        ASSERT_NE(0u, thread);
        WaitForSingleObject(reinterpret_cast<HANDLE>(thread), INFINITE);
        CloseHandle(reinterpret_cast<HANDLE>(thread));
#else
        pthread_attr_t attributes;
        ASSERT_EQ(0, pthread_attr_init(&attributes));
        ASSERT_EQ(0, pthread_attr_setstacksize(&attributes, STACK_BYTES));
        pthread_t thread;
        ASSERT_EQ(0, pthread_create(&thread, &attributes, [](void *argument) -> void * {
            (*static_cast<std::function<void()> *>(argument))();
            return nullptr;
        }, &function));
        pthread_attr_destroy(&attributes);
        pthread_join(thread, nullptr);
#endif
    }
}

/**
 * Learning everything takes far more stack than a match, and a stack that overflows in native code ends the robot program with no message.
 * So does this test: it does not fail, it ends the test program.
 */
TEST(StackTest, learningEverythingFitsInHalfOfTheSolverThreadsStack) {
#if defined(__SANITIZE_ADDRESS__)
    GTEST_SKIP() << "AddressSanitizer needs a larger stack";
#endif
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 12;
    scenario.shouldRecordBatches = true;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    const SimulationResult run = Simulation::run(scenario, config);
    config.tagEstimation = TagEstimationConfig::createLearnFull();
    config.odometryScaleMode = EstimationMode::ESTIMATED;
    for (auto &[cameraID, camera] : config.cameras)
        camera.mountMode = camera.timeOffsetMode = camera.intrinsicsMode = EstimationMode::ESTIMATED;

    bool isFaulted = true, hasPose = false;
    runOnSmallStack([&] {
        Localizer localizer(config);
        for (size_t i = 0; i < run.batches.size(); i++) {
            CycleBatch batch = run.batches[i];
            batch.shouldReinit = i == run.batches.size() / 2;
            batch.shouldFreezeMap = i + 5 == run.batches.size();
            hasPose = localizer.process(batch).hasPose;
        }
        isFaulted = localizer.isFaulted();
    });

    EXPECT_FALSE(isFaulted);
    EXPECT_TRUE(hasPose);
}
