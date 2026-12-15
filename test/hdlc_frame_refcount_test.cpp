// Host-side unit tests for IoFrame reference counting (issue #1).
//
// Exercises FramePool::acquire(), add_ref(), and release() directly, without
// the firmware runtime.  Compiled with EXCLUDE_CRC so no STM32 HAL is needed;
// test/stubs/cmsis_os.h supplies the critical-section macros.
//
// Run with the HostTests preset, from the repository root:
//
//   cmake --preset HostTests && cmake --build --preset HostTests
//   ctest --preset HostTests
//
// Prints FAIL lines and exits non-zero on failure.

#include "HdlcFrame.hpp"

#include <cstdio>
#include <cstdlib>

namespace mobilinkd { namespace tnc { namespace hdlc {
// HdlcFrame.cpp defines this in firmware; the tests need a definition for
// SegmentedBuffer's allocator pointer.
FrameSegmentPool frameSegmentPool;
}}}

namespace {

using namespace mobilinkd::tnc::hdlc;

int failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
            ++failures;                                                      \
        }                                                                    \
    } while (0)

void test_acquire_release_basics()
{
    FramePool<IoFrame, 4> pool;

    CHECK(pool.capacity() == 4);
    CHECK(pool.size() == 4);

    IoFrame* frame = pool.acquire();
    CHECK(frame != nullptr);
    CHECK(frame->ref_count() == 1);
    CHECK(pool.size() == 3);

    // Defaults are clean on a freshly acquired frame.
    CHECK(frame->size() == 0);
    CHECK(frame->port() == 0);
    CHECK(frame->kiss_ack_req() == false);
    CHECK(frame->tx_result() == TxResult::NONE);

    pool.release(frame);
    CHECK(pool.size() == 4);
}

void test_frame_stays_alive_until_last_release()
{
    FramePool<IoFrame, 4> pool;
    IoFrame* frame = pool.acquire();

    frame->port(7);
    frame->kiss_ack(0, 0x12);
    frame->kiss_ack(1, 0x34);
    frame->kiss_ack_req(true);
    frame->tx_result(TxResult::SENT);

    pool.add_ref(frame);
    CHECK(frame->ref_count() == 2);

    TxAck first_ack;
    pool.release(frame, &first_ack);

    // First consumer finished: not freed, not cleared, no ACK captured.
    CHECK(frame->ref_count() == 1);
    CHECK(pool.size() == 3);
    CHECK(first_ack.req == false);
    CHECK(frame->port() == 7);
    CHECK(frame->kiss_ack(0) == 0x12);
    CHECK(frame->kiss_ack(1) == 0x34);
    CHECK(frame->kiss_ack_req() == true);
    CHECK(frame->tx_result() == TxResult::SENT);

    TxAck last_ack;
    pool.release(frame, &last_ack);

    // Last reference: frame returns to the pool and ACK is captured.
    CHECK(pool.size() == 4);
    CHECK(last_ack.req == true);
    CHECK(last_ack.a0 == 0x12);
    CHECK(last_ack.a1 == 0x34);
    CHECK(last_ack.port == 7);
}

void test_release_clears_frame_for_reuse()
{
    FramePool<IoFrame, 4> pool;
    IoFrame* frame = pool.acquire();

    frame->port(9);
    frame->kiss_ack(0, 0xAA);
    frame->kiss_ack(1, 0xBB);
    frame->kiss_ack_req(true);
    frame->tx_completion_queue(reinterpret_cast<osMessageQId>(0x1234));
    frame->tx_result(TxResult::ABORTED);
    pool.release(frame);

    IoFrame* reused = nullptr;
    // Drain the pool to find the frame again; it must be clean.
    while (pool.size() != 0) {
        IoFrame* candidate = pool.acquire();
        if (candidate == nullptr) break;
        if (candidate == frame) {
            reused = candidate;
            break;
        }
        pool.release(candidate);
    }
    CHECK(reused != nullptr);
    if (reused != nullptr) {
        CHECK(reused->ref_count() == 1);
        CHECK(reused->size() == 0);
        CHECK(reused->port() == 0);
        CHECK(reused->kiss_ack(0) == 0);
        CHECK(reused->kiss_ack(1) == 0);
        CHECK(reused->kiss_ack_req() == false);
        CHECK(reused->tx_completion_queue() == nullptr);
        CHECK(reused->tx_result() == TxResult::NONE);
        pool.release(reused);
    }
}

void test_multiple_references()
{
    FramePool<IoFrame, 4> pool;
    IoFrame* frame = pool.acquire();

    pool.add_ref(frame);
    pool.add_ref(frame);
    pool.add_ref(frame);
    CHECK(frame->ref_count() == 4);
    CHECK(pool.size() == 3);

    for (int i = 0; i < 3; ++i) {
        pool.release(frame);
        CHECK(pool.size() == 3);
        CHECK(frame->ref_count() == 3 - i);
    }

    pool.release(frame);
    CHECK(pool.size() == 4);
}

void test_pool_capacity_respects_references()
{
    FramePool<IoFrame, 4> pool;
    IoFrame* frames[4] = {};

    for (int i = 0; i < 4; ++i) {
        frames[i] = pool.acquire();
        CHECK(frames[i] != nullptr);
    }
    CHECK(pool.size() == 0);
    CHECK(pool.acquire() == nullptr);

    // An extra reference on a held frame must not make it available.
    pool.add_ref(frames[0]);
    CHECK(frames[0]->ref_count() == 2);
    pool.release(frames[0]);
    CHECK(pool.size() == 0);
    CHECK(pool.acquire() == nullptr);

    pool.release(frames[0]);
    CHECK(pool.size() == 1);
    IoFrame* reclaimed = pool.acquire();
    CHECK(reclaimed != nullptr);
    CHECK(reclaimed->ref_count() == 1);
    pool.release(reclaimed);

    for (int i = 1; i < 4; ++i) {
        pool.release(frames[i]);
    }
    CHECK(pool.size() == 4);
}

void test_no_ack_unless_sent()
{
    FramePool<IoFrame, 4> pool;
    IoFrame* frame = pool.acquire();

    frame->kiss_ack_req(true);
    frame->tx_result(TxResult::CSMA_TIMEOUT);
    TxAck ack;
    pool.release(frame, &ack);
    CHECK(ack.req == false);

    frame = pool.acquire();
    frame->kiss_ack_req(false);
    frame->tx_result(TxResult::SENT);
    pool.release(frame, &ack);
    CHECK(ack.req == false);
}

} // namespace

int main()
{
    test_acquire_release_basics();
    test_frame_stays_alive_until_last_release();
    test_release_clears_frame_for_reuse();
    test_multiple_references();
    test_pool_capacity_respects_references();
    test_no_ack_unless_sent();

    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return EXIT_FAILURE;
    }
    std::printf("all hdlc frame refcount tests passed\n");
    return EXIT_SUCCESS;
}
