#include "LargeStack.h"

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <thread>

using namespace gtsamlocalizer::tools;

TEST(LargeStackTest, theFunctionRunsOnAThreadOfItsOwn) {
    std::thread::id thread = std::this_thread::get_id();
    EXPECT_EQ(5, runOnLargeStack([&] {
        thread = std::this_thread::get_id();
        return 5;
    }));
    EXPECT_NE(std::this_thread::get_id(), thread);
}

/** An exception that left the thread would end the process with no message. */
TEST(LargeStackTest, anExceptionReachesTheCaller) {
    try {
        runOnLargeStack([]() -> int { throw std::runtime_error("the reason"); });
        FAIL() << "nothing was thrown";
    } catch (const std::runtime_error &error) {
        EXPECT_EQ("the reason", std::string(error.what()));
    }
}
