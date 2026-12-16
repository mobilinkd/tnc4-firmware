// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#pragma once

#include <cstdint>

namespace mobilinkd { namespace tnc {

enum class GatedClock : uint8_t {
    Tim6,
    Tim7,
    Dac1,
    Opamp,
    COUNT
};

constexpr uint8_t clock_bit(GatedClock clock)
{
    return uint8_t(1u << static_cast<uint8_t>(clock));
}

// Pure ownership state. The firmware wrapper serialises every call with a
// FreeRTOS critical section; this header is HAL-free so it can be host-tested.
class ClockGateState
{
public:
    // Returns true when the caller must enable the hardware clock (0 -> 1).
    bool acquire(GatedClock clock)
    {
        const auto i = index(clock);
        const bool enable = users_[i] == 0;
        if (users_[i] != 0xFF) ++users_[i];
        return enable;
    }

    // Returns true when the caller must disable the hardware clock. That only
    // happens on the last release while disconnected (power_enabled_ == false).
    bool release(GatedClock clock)
    {
        const auto i = index(clock);
        if (users_[i] == 0) return false;
        --users_[i];
        return users_[i] == 0 && !power_enabled_;
    }

    // Called on runtime connect. Enables all managed clocks.
    uint8_t connect()
    {
        power_enabled_ = true;
        return all_clocks_mask();
    }

    // Called on runtime disconnect. Returns the bitmask of clocks that have no
    // active users and can be gated immediately. Held clocks are gated on their
    // owner's last release().
    uint8_t disconnect()
    {
        power_enabled_ = false;
        uint8_t mask = 0;
        for (uint8_t i = 0; i != static_cast<uint8_t>(GatedClock::COUNT); ++i) {
            if (users_[i] == 0) mask |= uint8_t(1u << i);
        }
        return mask;
    }

    bool power_enabled() const { return power_enabled_; }
    uint8_t usage(GatedClock clock) const { return users_[index(clock)]; }

    static constexpr uint8_t all_clocks_mask()
    {
        return uint8_t((1u << static_cast<uint8_t>(GatedClock::COUNT)) - 1u);
    }

private:
    static constexpr uint8_t index(GatedClock clock)
    {
        return static_cast<uint8_t>(clock);
    }

    uint8_t users_[static_cast<uint8_t>(GatedClock::COUNT)] = {};
    bool power_enabled_ = true;
};

}} // mobilinkd::tnc
