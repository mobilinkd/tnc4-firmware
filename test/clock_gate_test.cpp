// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.
//
// Host-side unit tests for runtime peripheral clock ownership.

#include "ClockGateState.hpp"

#include <cstdio>
#include <cstdlib>

namespace {

int failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
            ++failures;                                                      \
        }                                                                    \
    } while (0)

void test_acquire_release_connected()
{
    using namespace mobilinkd::tnc;

    ClockGateState state;

    CHECK(state.power_enabled());
    CHECK(state.acquire(GatedClock::Tim6));   // 0 -> 1: enable clock
    CHECK(!state.acquire(GatedClock::Tim6));  // 1 -> 2: already enabled
    CHECK(state.usage(GatedClock::Tim6) == 2);
    CHECK(!state.release(GatedClock::Tim6));  // 2 -> 1: still in use
    CHECK(!state.release(GatedClock::Tim6));  // 1 -> 0: connected, leave on
    CHECK(state.usage(GatedClock::Tim6) == 0);
}

void test_disconnect_gates_only_idle_clocks()
{
    using namespace mobilinkd::tnc;

    ClockGateState state;
    CHECK(state.acquire(GatedClock::Tim6));

    const uint8_t mask = state.disconnect();
    CHECK(!state.power_enabled());
    CHECK((mask & clock_bit(GatedClock::Tim6)) == 0);
    CHECK((mask & clock_bit(GatedClock::Tim7)) != 0);
    CHECK((mask & clock_bit(GatedClock::Dac1)) != 0);
    CHECK((mask & clock_bit(GatedClock::Opamp)) != 0);

    // Last release after disconnect must gate the held clock.
    CHECK(state.release(GatedClock::Tim6));
    CHECK(state.usage(GatedClock::Tim6) == 0);
    CHECK(!state.release(GatedClock::Tim6));  // underflow is safe / ignored
}

void test_acquire_while_disconnected_and_reconnect()
{
    using namespace mobilinkd::tnc;

    ClockGateState state;
    state.disconnect();
    CHECK(!state.power_enabled());

    // A thread that runs while disconnected can still take ownership.
    CHECK(state.acquire(GatedClock::Dac1));
    CHECK(state.release(GatedClock::Dac1));

    CHECK(state.connect() == ClockGateState::all_clocks_mask());
    CHECK(state.power_enabled());

    // Connected release does not gate clocks.
    CHECK(state.acquire(GatedClock::Dac1));
    CHECK(!state.release(GatedClock::Dac1));
}

} // namespace

int main()
{
    test_acquire_release_connected();
    test_disconnect_gates_only_idle_clocks();
    test_acquire_while_disconnected_and_reconnect();

    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return EXIT_FAILURE;
    }
    std::printf("all clock gate tests passed\n");
    return EXIT_SUCCESS;
}
