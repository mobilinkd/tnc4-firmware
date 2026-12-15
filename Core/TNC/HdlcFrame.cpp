// Copyright 2015-2021 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#include "HdlcFrame.hpp"
#include "IOEventTask.h"
#include "Log.h"
#include "main.h"
#include "cmsis_os.h"

namespace mobilinkd { namespace tnc { namespace hdlc {

FrameSegmentPool frameSegmentPool __attribute__((section(".rambss")));

IoFramePool& ioFramePool() {
    static IoFramePool pool;
    return pool;
}

namespace {

void post_tx_ack(const TxAck& ack)
{
    // IO event messages keep the command in bits 16..26 and the argument in
    // bits 0..15.  The two opaque ack bytes fill the argument exactly; the
    // port nibble rides in the command code (36..51).  Do not move the port
    // above bit 16: bits 27+ collide with the cmd < FLASH_BASE pointer
    // discriminator in IOEventTask.
    const uint32_t event =
        ((static_cast<uint32_t>(CMD_TX_ACK >> 16) + ack.port) << 16)
        | (static_cast<uint32_t>(ack.a0) << 8)
        | ack.a1;

    if (osMessagePut(ioEventQueueHandle, event, 0) != osOK)
    {
        WARN("TX ACK queue full; dropping ACK");
    }
}

} // namespace

void release(IoFrame* frame)
{
    // The single choke point for frame lifetime.  Capturing the ACK here rather
    // than in each encoder means no transmit path can forget to post one, and
    // every failure path (CSMA timeout, aborted encode, drop) is excluded by
    // the tx_result guard inside the pool instead of by per-site code.
    TxAck ack;
    ioFramePool().release(frame, &ack);
    if (ack.req) post_tx_ack(ack);
}

void add_ref(IoFrame* frame)
{
    ioFramePool().add_ref(frame);
}

IoFrame* acquire()
{
    auto result = ioFramePool().acquire();
    if (result == nullptr) CxxErrorHandler();
    return result;
}


IoFrame* acquire_wait()
{
    IoFrame* result = nullptr;
    while ((result = ioFramePool().acquire()) == nullptr) {
        osThreadYield();
    }
    return result;
}

IoFrame* try_acquire()
{
    return ioFramePool().acquire();
}

}}} // mobilinkd::tnc::hdlc
