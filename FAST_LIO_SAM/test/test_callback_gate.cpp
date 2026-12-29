#include "fast_lio_sam/core/runtime/callback_gate.hpp"

#include <atomic>
#include <chrono>
#include <future>
#include <stdexcept>
#include <thread>

#include <gtest/gtest.h>

namespace fast_lio_sam {
namespace core {
namespace {

using std::chrono::milliseconds;
using std::chrono::seconds;

constexpr seconds kLimit{5};        // for everything that must happen

// Reads the private flag of the gate without its lock. An explicit instantiation may name
// private members, so the gate needs no function for this test.
bool IsClosed(const CallbackGate &gate);

template <std::atomic<bool> CallbackGate::*kClosed>
struct ClosedFlag {
    friend bool IsClosed(const CallbackGate &gate) { return gate.*kClosed; }
};
template struct ClosedFlag<&CallbackGate::closed_>;

TEST(CallbackGate, RunsCallbacksUntilItIsClosed) {
    CallbackGate gate;
    int calls = 0;
    EXPECT_TRUE(gate.Run([&] { calls++; }));
    EXPECT_TRUE(gate.Run([&] { calls++; }));
    EXPECT_FALSE(IsClosed(gate));
    gate.Close();
    EXPECT_TRUE(IsClosed(gate));
    EXPECT_FALSE(gate.Run([&] { calls++; }));
    gate.Close();       // once more has no effect
    EXPECT_FALSE(gate.Run([&] { calls++; }));
    EXPECT_EQ(calls, 2);
}

TEST(CallbackGate, SeveralCallbacksRunAtOnce) {
    CallbackGate gate;
    std::promise<void> first_inside;
    std::promise<void> second_inside;
    std::future_status met = std::future_status::timeout;
    std::thread first([&] {
        gate.Run([&] {
            first_inside.set_value();
            met = second_inside.get_future().wait_for(kLimit);
        });
    });
    const std::future_status entered = first_inside.get_future().wait_for(kLimit);
    gate.Run([&] { second_inside.set_value(); });
    first.join();
    EXPECT_EQ(entered, std::future_status::ready);
    EXPECT_EQ(met, std::future_status::ready);
}

TEST(CallbackGate, CloseWaitsForRunningCallbacksOnly) {
    CallbackGate gate;
    std::promise<void> inside;
    std::promise<void> release;
    std::atomic<bool> finished{false};
    std::thread running([&] {
        gate.Run([&] {
            inside.set_value();
            release.get_future().wait();
            finished = true;
        });
    });
    const std::future_status entered = inside.get_future().wait_for(kLimit);

    std::promise<bool> closed;
    std::future<bool> finished_at_close = closed.get_future();
    std::thread closer([&] {
        gate.Close();
        closed.set_value(finished);
    });
    // Until the release this thread never takes the lock of the gate: it could wait for ever.
    const auto deadline = std::chrono::steady_clock::now() + kLimit;
    while (!IsClosed(gate) && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::yield();
    }
    const bool closed_while_running = IsClosed(gate);
    // refused at once, or only after the release if the lock prefers the waiting Close()
    bool late_ran = false;
    bool late_accepted = true;
    std::thread late([&] { late_accepted = gate.Run([&] { late_ran = true; }); });
    const std::future_status before_release = finished_at_close.wait_for(milliseconds(50));

    release.set_value();
    running.join();
    late.join();
    closer.join();
    EXPECT_EQ(entered, std::future_status::ready);
    EXPECT_TRUE(closed_while_running);
    EXPECT_FALSE(late_ran);
    EXPECT_FALSE(late_accepted);
    EXPECT_EQ(before_release, std::future_status::timeout);
    EXPECT_TRUE(finished_at_close.get());
}

TEST(CallbackGate, AnExceptionLeavesTheGate) {
    CallbackGate gate;
    EXPECT_THROW(gate.Run([] { throw std::runtime_error("callback"); }), std::runtime_error);
    EXPECT_TRUE(gate.Run([] {}));
    gate.Close();       // would wait for ever if the callback still counted
    EXPECT_FALSE(gate.Run([] {}));
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
