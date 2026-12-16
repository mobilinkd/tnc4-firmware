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
#include <iterator>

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

uint8_t byte_at(IoFrame* frame, size_t index)
{
    auto it = frame->begin();
    std::advance(it, index);
    return *it;
}

void put_payload(IoFrame* frame, uint8_t seed, size_t count)
{
    for (size_t i = 0; i < count; ++i) {
        CHECK(frame->push_back(uint8_t(seed + i)));
    }
}

void check_payload(IoFrame* frame, uint8_t seed, size_t count)
{
    CHECK(frame->size() == count);
    if (frame->size() != count) return;
    for (size_t i = 0; i < count; ++i) {
        CHECK(byte_at(frame, i) == uint8_t(seed + i));
    }
}

TxAck sentinel_ack()
{
    TxAck ack;
    ack.req = true;
    ack.a0 = 0xA0;
    ack.a1 = 0xB0;
    ack.port = 0x0C;
    return ack;
}

void check_ack_unchanged(const TxAck& ack)
{
    CHECK(ack.req == true);
    CHECK(ack.a0 == 0xA0);
    CHECK(ack.a1 == 0xB0);
    CHECK(ack.port == 0x0C);
}

// Acquire all frames in a pool; returns true only if every acquisition
// succeeded, so callers can safely dereference frames[].
bool acquire_all(FramePool<IoFrame, 4>& pool, IoFrame* frames[4])
{
    for (int i = 0; i < 4; ++i) {
        frames[i] = pool.acquire();
        CHECK(frames[i] != nullptr);
        if (frames[i] == nullptr) {
            for (int j = 0; j < i; ++j) pool.release(frames[j]);
            return false;
        }
    }
    return true;
}

void test_acquire_release_basics()
{
    FramePool<IoFrame, 4> pool;

    CHECK(pool.capacity() == 4);
    CHECK(pool.size() == 4);

    IoFrame* frame = pool.acquire();
    CHECK(frame != nullptr);
    if (frame == nullptr) return;

    CHECK(frame->ref_count() == 1);
    CHECK(pool.size() == 3);

    // Defaults are clean on a freshly acquired frame.
    CHECK(frame->size() == 0);
    CHECK(frame->port() == 0);
    CHECK(frame->kiss_ack_req() == false);
    CHECK(frame->tx_result() == TxResult::NONE);
    CHECK(frame->tx_generation() == 0);

    pool.release(frame);
    CHECK(pool.size() == 4);
}

void test_frame_stays_alive_until_last_release()
{
    FramePool<IoFrame, 4> pool;
    IoFrame* frame = pool.acquire();
    CHECK(frame != nullptr);
    if (frame == nullptr) return;

    put_payload(frame, 0xDE, 3);
    check_payload(frame, 0xDE, 3);
    frame->port(7);
    frame->kiss_ack(0, 0x12);
    frame->kiss_ack(1, 0x34);
    frame->kiss_ack_req(true);
    frame->tx_result(TxResult::SENT);

    pool.add_ref(frame);
    CHECK(frame->ref_count() == 2);

    TxAck first_ack = sentinel_ack();
    pool.release(frame, &first_ack);

    // First consumer finished: not freed, not cleared, no ACK captured.
    CHECK(frame->ref_count() == 1);
    CHECK(pool.size() == 3);
    check_ack_unchanged(first_ack);
    check_payload(frame, 0xDE, 3);
    CHECK(frame->port() == 7);
    CHECK(frame->kiss_ack(0) == 0x12);
    CHECK(frame->kiss_ack(1) == 0x34);
    CHECK(frame->kiss_ack_req() == true);
    CHECK(frame->tx_result() == TxResult::SENT);

    TxAck last_ack = sentinel_ack();
    last_ack.req = false;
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
    IoFrame* frames[4] = {};
    if (!acquire_all(pool, frames)) return;

    // Exhaust the pool, then release one frame; it is the only free frame,
    // so the next acquire must return the same one without depending on
    // free-list ordering.
    IoFrame* target = frames[0];
    put_payload(target, 0x11, 4);
    check_payload(target, 0x11, 4);
    target->port(9);
    target->kiss_ack(0, 0xAA);
    target->kiss_ack(1, 0xBB);
    target->kiss_ack_req(true);
    char dummy_queue = 0;
    target->tx_completion_queue(&dummy_queue);
    target->tx_result(TxResult::ABORTED);
    target->tx_generation(7);

    pool.release(target);
    CHECK(pool.size() == 1);

    IoFrame* reused = pool.acquire();
    CHECK(reused != nullptr);
    if (reused != nullptr) {
        CHECK(reused == target);
        CHECK(reused->ref_count() == 1);
        CHECK(reused->size() == 0);
        CHECK(reused->port() == 0);
        CHECK(reused->kiss_ack(0) == 0);
        CHECK(reused->kiss_ack(1) == 0);
        CHECK(reused->kiss_ack_req() == false);
        CHECK(reused->tx_completion_queue() == nullptr);
        CHECK(reused->tx_result() == TxResult::NONE);
        CHECK(reused->tx_generation() == 0);
        pool.release(reused);
    }

    for (int i = 1; i < 4; ++i) pool.release(frames[i]);
    CHECK(pool.size() == 4);
}

void test_multiple_references()
{
    FramePool<IoFrame, 4> pool;
    IoFrame* frame = pool.acquire();
    CHECK(frame != nullptr);
    if (frame == nullptr) return;

    put_payload(frame, 0x30, 2);
    pool.add_ref(frame);
    pool.add_ref(frame);
    pool.add_ref(frame);
    CHECK(frame->ref_count() == 4);
    CHECK(pool.size() == 3);

    for (int i = 0; i < 3; ++i) {
        pool.release(frame);
        CHECK(pool.size() == 3);
        CHECK(frame->ref_count() == 3 - i);
        check_payload(frame, 0x30, 2);
    }

    pool.release(frame);
    CHECK(pool.size() == 4);
}

void test_pool_capacity_respects_references()
{
    FramePool<IoFrame, 4> pool;
    IoFrame* frames[4] = {};
    if (!acquire_all(pool, frames)) return;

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
    if (reclaimed != nullptr) {
        CHECK(reclaimed == frames[0]);
        CHECK(reclaimed->ref_count() == 1);
        pool.release(reclaimed);
    }

    for (int i = 1; i < 4; ++i) {
        pool.release(frames[i]);
    }
    CHECK(pool.size() == 4);
}

void test_no_ack_unless_sent()
{
    FramePool<IoFrame, 4> pool;

    IoFrame* frame = pool.acquire();
    CHECK(frame != nullptr);
    if (frame == nullptr) return;

    frame->kiss_ack_req(true);
    frame->kiss_ack(0, 0x12);
    frame->kiss_ack(1, 0x34);
    frame->port(5);
    frame->tx_result(TxResult::CSMA_TIMEOUT);
    TxAck ack = sentinel_ack();
    pool.release(frame, &ack);
    check_ack_unchanged(ack);

    frame = pool.acquire();
    CHECK(frame != nullptr);
    if (frame == nullptr) return;
    frame->kiss_ack_req(false);
    frame->kiss_ack(0, 0x12);
    frame->kiss_ack(1, 0x34);
    frame->port(5);
    frame->tx_result(TxResult::SENT);
    ack = sentinel_ack();
    pool.release(frame, &ack);
    check_ack_unchanged(ack);

    // A SENT ACK-requesting frame released without an output pointer must
    // not dereference a null ack_out.
    frame = pool.acquire();
    CHECK(frame != nullptr);
    if (frame == nullptr) return;
    frame->kiss_ack_req(true);
    frame->kiss_ack(0, 0x12);
    frame->kiss_ack(1, 0x34);
    frame->port(5);
    frame->tx_result(TxResult::SENT);
    pool.release(frame);
    CHECK(pool.size() == 4);

    IoFrame* next = pool.acquire();
    CHECK(next != nullptr);
    if (next != nullptr) pool.release(next);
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
