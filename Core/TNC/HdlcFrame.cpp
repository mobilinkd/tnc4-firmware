// Copyright 2015-2021 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#include "HdlcFrame.hpp"
#include "Log.h"
#include "main.h"
#include "cmsis_os.h"

namespace mobilinkd { namespace tnc { namespace hdlc {

FrameSegmentPool frameSegmentPool __attribute__((section(".rambss")));

IoFramePool& ioFramePool() {
    static IoFramePool pool;
    return pool;
}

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
