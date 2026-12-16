// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.
//
// Host-side tests for transmit abort generations.

#include "TxAbortState.hpp"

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

void test_abort_invalidates_only_older_frames()
{
    using namespace mobilinkd::tnc;

    TxAbortState state;

    const uint32_t first_frame = state.current();
    CHECK(!state.aborted(first_frame));

    // A frame started before abort() is cancelled.
    state.abort();
    CHECK(state.aborted(first_frame));

    // A frame started after abort() carries the new generation and runs.
    const uint32_t second_frame = state.current();
    CHECK(second_frame != first_frame);
    CHECK(!state.aborted(second_frame));

    // A second abort cancels the second frame as well.
    state.abort();
    CHECK(state.aborted(second_frame));
    CHECK(state.aborted(first_frame));
}

} // namespace

int main()
{
    test_abort_invalidates_only_older_frames();

    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return EXIT_FAILURE;
    }
    std::printf("all tx abort state tests passed\n");
    return EXIT_SUCCESS;
}
