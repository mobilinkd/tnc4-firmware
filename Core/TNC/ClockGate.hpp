// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#pragma once

#include "ClockGateState.hpp"

namespace mobilinkd { namespace tnc {

void clock_acquire(GatedClock clock);
void clock_release(GatedClock clock);
void configure_runtime_clocks_on_connect();
void configure_runtime_clocks_on_disconnect();

// RAII clock ownership. Pass active=false when the guard is conditional.
class ClockGuard
{
public:
    explicit ClockGuard(GatedClock clock, bool active = true)
    : clock_(clock), active_(active)
    {
        if (active_) clock_acquire(clock_);
    }

    ~ClockGuard()
    {
        if (active_) clock_release(clock_);
    }

    ClockGuard(const ClockGuard&) = delete;
    ClockGuard& operator=(const ClockGuard&) = delete;

private:
    GatedClock clock_;
    bool active_;
};

}} // mobilinkd::tnc
