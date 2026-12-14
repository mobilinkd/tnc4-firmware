// Copyright 2016 Rob Riggs <rob@mobilinkd.com>
// All rights reserved.

#include <Log.h>
#include "Kiss.hpp"
#include "KissHardware.hpp"
#include "ModulatorTask.hpp"
#include "PortInterface.hpp"

// extern osMessageQId hdlcOutputQueueHandle;

namespace mobilinkd { namespace tnc { namespace kiss {

bool push_kiss_payload(hdlc::IoFrame* frame, uint8_t c, uint8_t& ack_bytes)
{
    if (frame->type() == FRAME_DATA_ACK and ack_bytes < 2)
    {
        frame->kiss_ack(ack_bytes, c);
        frame->kiss_ack_req(true);
        ++ack_bytes;
        return true;
    }
    return frame->push_back(c);
}

void drain_tx_acks()
{
    // Pop everything before writing anything: ioport->write() can block on a
    // slow USB or UART host, and holding the ring while it does would stall
    // frame release in every other task.
    constexpr size_t MAX_BATCH = 8;
    hdlc::TxAck acks[MAX_BATCH];
    size_t count = 0;
    while (count != MAX_BATCH and hdlc::pop_tx_ack(acks[count])) ++count;

    for (size_t i = 0; i != count; ++i)
    {
        // Echo the port nibble so an M17 0x1C (encapsulated) or 0x2C (voice)
        // request comes back as 0x1C / 0x2C.  Never echo the received byte
        // whole: it may carry bits that are not ours to return.
        const uint8_t reply = FRAME_DATA_ACK | (acks[i].port << 4);
        const uint8_t payload[2] = {acks[i].a0, acks[i].a1};

        const bool ok = ioport->write(payload, 2, reply, 100);
        if (not ok)
        {
            WARN("Failed to write KISS ACK");
        }
    }
}

void handle_frame(uint8_t frame_type, hdlc::IoFrame* frame) {

    if (frame->size() == 0) {
        hdlc::release(frame);
        return;
    }

    uint8_t value = *(frame->begin());
    switch (frame_type) {
    case kiss::FRAME_DATA:
        TNC_DEBUG("FRAME_DATA");
        // osMessagePut(hdlcOutputQueueHandle, (uint32_t) frame, 0);
        break;
    case kiss::FRAME_TX_DELAY:
        TNC_DEBUG("FRAME_TX_DELAY");
        kiss::settings().txdelay = value;
        hdlc::release(frame);
        updateModulator();
        break;
    case kiss::FRAME_P_PERSIST:
        TNC_DEBUG("FRAME_P_PERSIST");
        kiss::settings().ppersist = value;
        hdlc::release(frame);
        updateModulator();
        break;
    case kiss::FRAME_SLOT_TIME:
        TNC_DEBUG("FRAME_SLOT_TIME");
        kiss::settings().slot = value;
        hdlc::release(frame);
        updateModulator();
        break;
    case kiss::FRAME_TX_TAIL:
        TNC_DEBUG("FRAME_TX_TAIL");
        // Ignore.
        hdlc::release(frame);
        break;
    case kiss::FRAME_DUPLEX:
        TNC_DEBUG("FRAME_DUPLEX");
        kiss::settings().duplex = value;
        hdlc::release(frame);
        updateModulator();
        break;
    case kiss::FRAME_HARDWARE:
        TNC_DEBUG("FRAME_HARDWARE");
        kiss::settings().handle_request(frame);
        hdlc::release(frame);
        break;
    case kiss::FRAME_LOG:
        TNC_DEBUG("FRAME_LOG");
        hdlc::release(frame);
        // IGNORE
        break;
    case kiss::FRAME_RETURN:
        TNC_DEBUG("FRAME_RETURN");
        hdlc::release(frame);
        // Leave KISS mode
        break;
    default:
        TNC_DEBUG("Unknown KISS frame type");
        hdlc::release(frame);
    }
}

}}} // mobilinkd::tnc::kiss
