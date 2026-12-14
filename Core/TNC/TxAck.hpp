// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.
//
// KISS ACK mode: deferred acknowledgement records.
//
// The ACK contract is "the frame was queued for transmit and its buffer is
// free again".  The buffer is freed in exactly one place (hdlc::release()),
// so a record is created there and nowhere else.  This file only carries the
// record from the releasing task to the IO task, which owns the host port.

#pragma once

#include <cstdint>
#include <cstddef>

namespace mobilinkd { namespace tnc { namespace hdlc {

/**
 * One pending host acknowledgement.
 *
 * a0/a1 are the two opaque bytes the host chose.  BPQ puts them out low byte
 * first, Dire Wolf reads them high byte first; the TNC must not care, so they
 * are stored and echoed in arrival order.  port is the command-byte high
 * nibble, echoed back so M17 frame-type selection survives the round trip.
 */
struct TxAck
{
    bool req{false};
    uint8_t a0{0};
    uint8_t a1{0};
    uint8_t port{0};
};

/// Queue an ACK for the IO task and wake it.  Never blocks: a full ring drops
/// the record and logs, because release() is on every frame-lifetime path and
/// stalling there would be worse than a lost ACK (the host runs a guard timer).
void post_tx_ack(const TxAck& ack);

/// True when at least one ACK is waiting.  Cheap; intended for the top of the
/// IO event loop, which covers a lost wake token.
bool tx_acks_pending();

/// Pop one ACK.  Returns false when the ring is empty.
bool pop_tx_ack(TxAck& out);

}}} // mobilinkd::tnc::hdlc
