// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#pragma once

#include <atomic>
#include <cstdint>

namespace mobilinkd { namespace tnc {

// Monotonic transmit abort generation.  Encoders capture the value stamped on a
// frame when it is admitted to the TX path; abort() invalidates every frame
// carrying an older value, while frames admitted after the abort carry the new
// generation and proceed.  The increment is atomic because abort() can be
// called from both task and ISR context.
class TxAbortState
{
public:
    uint32_t current() const
    {
        return generation_.load(std::memory_order_acquire);
    }

    void abort()
    {
        generation_.fetch_add(1, std::memory_order_acq_rel);
    }

    bool aborted(uint32_t generation) const
    {
        return current() != generation;
    }

private:
    std::atomic<uint32_t> generation_{0};
};

}} // mobilinkd::tnc
