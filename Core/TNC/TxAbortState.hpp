// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#pragma once

#include <cstdint>

namespace mobilinkd { namespace tnc {

// Monotonic transmit abort generation.  Encoders capture current() when they
// start a frame; abort() invalidates every frame that captured an older value,
// while frames started after the abort capture the new generation and proceed.
class TxAbortState
{
public:
    uint32_t current() const { return generation_; }

    void abort()
    {
        generation_ = generation_ + 1;
    }

    bool aborted(uint32_t generation) const
    {
        return generation != generation_;
    }

private:
    volatile uint32_t generation_ = 0;
};

}} // mobilinkd::tnc
