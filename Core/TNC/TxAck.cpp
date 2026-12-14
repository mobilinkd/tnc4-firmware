// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#include "TxAck.hpp"
#include "IOEventTask.h"
#include "Log.h"
#include "main.h"
#include "cmsis_os.h"

namespace mobilinkd { namespace tnc { namespace hdlc {

namespace {

// Sized for a burst of back-to-back frames, not for a whole session: the IO
// task drains on every wake, so eight is far more than one 100 ms tick can
// produce.  Overflow is a logged drop, never a stall.
constexpr size_t RING_SIZE = 8;

TxAck ring_[RING_SIZE];
size_t head_ = 0;       // next slot to write
size_t count_ = 0;      // entries in the ring

// Single writer: whichever task happens to drop the refcount to zero.
// Single reader: the IO task.  Count is authoritative, so head_ and count_
// are enough to find the oldest entry.
inline size_t tail_index() { return (head_ + RING_SIZE - count_) % RING_SIZE; }

} // namespace

void post_tx_ack(const TxAck& ack)
{
    bool posted = false;

    auto x = taskENTER_CRITICAL_FROM_ISR();
    if (count_ != RING_SIZE)
    {
        ring_[head_] = ack;
        head_ = (head_ + 1) % RING_SIZE;
        ++count_;
        posted = true;
    }
    taskEXIT_CRITICAL_FROM_ISR(x);

    if (not posted)
    {
        WARN("TX ACK ring full; dropping one ACK");
        return;
    }

    // A failure here is harmless: the IO task also drains at the top of its
    // loop, so the record is picked up on the next wake even if the token is
    // lost to a full shared queue.
    osMessagePut(ioEventQueueHandle, CMD_TX_ACK, 0);
}

bool tx_acks_pending()
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    bool pending = count_ != 0;
    taskEXIT_CRITICAL_FROM_ISR(x);
    return pending;
}

bool pop_tx_ack(TxAck& out)
{
    bool popped = false;

    auto x = taskENTER_CRITICAL_FROM_ISR();
    if (count_ != 0)
    {
        out = ring_[tail_index()];
        --count_;
        popped = true;
    }
    taskEXIT_CRITICAL_FROM_ISR(x);

    return popped;
}

}}} // mobilinkd::tnc::hdlc
