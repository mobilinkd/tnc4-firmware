// Copyright 2015-2021 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#pragma once

#ifndef EXCLUDE_CRC
#include "stm32l4xx_hal.h"
extern CRC_HandleTypeDef hcrc;
#endif

#include "cmsis_os.h"

#include <Log.h>
#include "SegmentedBuffer.hpp"

#include <boost/intrusive/list.hpp>

#include <iterator>
#include <algorithm>

namespace mobilinkd { namespace tnc { namespace hdlc {


using boost::intrusive::list_base_hook;
using boost::intrusive::list;
using boost::intrusive::constant_time_size;

enum class TxResult : uint8_t
{
    NONE = 0,           // Not transmitted yet
    SENT = 1,           // Frame transmitted successfully
    CSMA_TIMEOUT = 2,   // CSMA timed out, frame dropped
    ABORTED = 3,        // Transmission aborted (DAC underrun, etc.)
};

/**
 * One pending host acknowledgement, captured when the last reference to an
 * ACK-mode frame is released.
 *
 * a0/a1 are the two opaque bytes the host chose; they are echoed in arrival
 * order and never interpreted.  port is the command-byte high nibble, echoed
 * back so M17 frame-type selection survives the round trip.
 */
struct TxAck
{
    bool req{false};
    uint8_t a0{0};
    uint8_t a1{0};
    uint8_t port{0};
};

template <typename POOL, POOL* allocator>
class Frame : public list_base_hook<>
{
public:
    typedef POOL pool_type;
    typedef buffer::SegmentedBuffer<POOL, allocator> data_type;
    typedef typename data_type::iterator iterator;

    enum Type {
        DATA = 0, TX_DELAY, P_PERSIST, SLOT_TIME, TX_TAIL, DUPLEX, HARDWARE,
        TEXT, LOG};

    enum Source { RF_DATA = 0x80, BERT = 0x30, STREAM = 0x20, PACKET = 0x10 };

private:
    data_type data_;
    int crc_{-1};
    int fcs_{-2};
    bool complete_{false};
    uint8_t frame_type_{Type::DATA};
    uint8_t kiss_port_{0};      // KISS ingress port (command byte high nibble).
    // KISS ACK mode.  Two opaque bytes, echoed in arrival order: BPQ sends low
    // byte first and Dire Wolf reads high byte first, and both work only
    // because the TNC never interprets them.  A single uint16_t would force an
    // endianness choice, so keep the array.
    uint8_t kiss_ack_[2]{0, 0};
    bool kiss_ack_req_{false};  // frame arrived as 0x?C: acknowledge on release
    uint8_t ref_count_{1};
    osMessageQId tx_completion_queue_{0};
    TxResult tx_result_{TxResult::NONE};
    // Abort generation stamped when the frame is admitted to the TX path.  It
    // is immutable for the life of the frame so a frame queued before abort can
    // never be mistaken for work admitted after the abort.
    uint32_t tx_generation_{0};

#ifndef EXCLUDE_CRC
    uint16_t compute_crc(iterator first) {

        uint16_t bytes = data_.size();
        uint16_t block_size = std::min(bytes, POOL::chunk_type::size());

        uint32_t checksum = HAL_CRC_Calculate(&hcrc, (uint32_t*) &(*first), block_size);

        bytes -= block_size;
        std::advance(first, block_size);

        while (bytes) {
            block_size = std::min(bytes, POOL::chunk_type::size());
            checksum = HAL_CRC_Accumulate(&hcrc, (uint32_t*) &(*first), block_size);
            bytes -= block_size;
            std::advance(first, block_size);
        }

        checksum ^= 0xFFFF;  // Compliment
        checksum <<= 16;     // Shift
        asm volatile("rbit %0, %0" : "+r" (checksum)); // Reverse
        uint16_t result = checksum & 0xFFFF;
        TNC_DEBUG("CRC = %hx", result);
        return result;
    }
#else
    uint16_t compute_crc(iterator first, iterator last) {return 0;}
#endif

    template <typename, size_t>
    friend class FramePool;

public:
    Frame()
    : list_base_hook<>(), data_(), crc_(-1), fcs_(-2), complete_(false),
      kiss_port_(0), ref_count_(1)
    {}

    // type() is the low nibble: the KISS command / HDLC frame type.  source()
    // is the high nibble: the RF-origin flag plus the RX frame tag.  Both
    // setters assign their nibble; neither ORs, so a second call cannot leave
    // stale bits behind.  The KISS ingress port is kept separately in
    // kiss_port_ -- it must never share bits with RF_DATA.
    uint8_t type() const {return frame_type_ & 0x0F;}
    void type(uint8_t t) {frame_type_ = (frame_type_ & 0xF0) | (t & 0x0F);}

    uint8_t source() const {return frame_type_ & 0xF0;}
    void source(uint8_t s) {frame_type_ = (frame_type_ & 0x0F) | (s & 0xF0);}

    // KISS ingress port: the high nibble of the command byte as received from
    // the host.  Zero for anything not produced by a KISS parser (frames off
    // the air, frames built internally), which reads as basic packet mode.
    uint8_t port() const {return kiss_port_;}
    void port(uint8_t p) {kiss_port_ = p & 0x0F;}

    // KISS ACK mode.  i is the byte index (0 then 1), not an endianness
    // choice: the two bytes are opaque and echoed exactly as received.
    uint8_t kiss_ack(uint8_t i) const {return kiss_ack_[i & 1];}
    void kiss_ack(uint8_t i, uint8_t v) {kiss_ack_[i & 1] = v;}

    bool kiss_ack_req() const {return kiss_ack_req_;}
    void kiss_ack_req(bool r) {kiss_ack_req_ = r;}

    osMessageQId tx_completion_queue() const { return tx_completion_queue_; }
    void tx_completion_queue(osMessageQId q) { tx_completion_queue_ = q; }

    TxResult tx_result() const { return tx_result_; }
    void tx_result(TxResult r) { tx_result_ = r; }

    uint32_t tx_generation() const { return tx_generation_; }
    void tx_generation(uint32_t g) { tx_generation_ = g; }

    void clear() {
        data_.clear();
        crc_ = -1;
        fcs_ = -2;
        complete_ = false;
        frame_type_ = 0;    // RF_DATA.
        kiss_port_ = 0;
        kiss_ack_[0] = 0;
        kiss_ack_[1] = 0;
        kiss_ack_req_ = false;
        ref_count_ = 1;
        tx_completion_queue_ = 0;
        tx_result_ = TxResult::NONE;
        tx_generation_ = 0;
    }

    void assign(data_type& data) {
        data_.splice(data_.end(), data);
    }

    uint16_t size() const {return data_.size();}
    bool resize(uint16_t size) {return data_.resize(size);}

    uint16_t crc() const {return crc_;}
    uint16_t fcs() const {return fcs_;}

    bool complete() const {return complete_;}

    bool ok() const {return crc_ == 0x0f47; /*0xf0b8;*/}

    uint8_t ref_count() const { return ref_count_; }

    typename data_type::iterator begin() { return data_.begin(); }
    typename data_type::iterator end() { return data_.end(); }

    bool push_back(uint8_t value)
    {
        return data_.push_back(value);
    }

    // TX frames have the checksums added.  Returns false if a chunk
    // could not be allocated growth-wise; on failure neither crc_ nor
    // complete_ is set.  There is no pop_back, so a failure after the
    // first FCS byte leaves a half-written FCS: callers must discard
    // the frame, never retry it in place.
    bool add_fcs() {
        if (data_.size() == 0) return false;  // Empty TX frame has no valid CRC.
        fcs_ = compute_crc(data_.begin());
        if (!data_.push_back(uint8_t(fcs_ & 0xFF))) return false;
        if (!data_.push_back(uint8_t((fcs_ >> 8) & 0xFF))) return false;
        crc_ = 0x0f47;
        complete_ = true;
        return true;
    }

    void parse_fcs() {              // RX frames have the checksums parsed.
        auto it = data_.begin();
        std::advance(it, data_.size() - 2);
        fcs_ = (*it);
        ++it;
        fcs_ |= (*it) << 8;
        TNC_DEBUG("FCS = %hx", fcs_);
        crc_ = compute_crc(data_.begin());
        complete_ = true;
    }
};

template <typename Frame, size_t SIZE = 16>
class FramePool
{
public:
    typedef Frame frame_type;
    typedef list<frame_type, constant_time_size<false>> FrameList;

private:
    static const uint16_t FRAME_COUNT = SIZE;
    frame_type frames_[FRAME_COUNT];
    FrameList free_list_;

public:
    FramePool()
    : frames_(), free_list_()
    {
        for (auto& frame : frames_) {
            free_list_.push_back(frame);
        }
    }

    uint16_t size() const {return free_list_.size();}

    static constexpr uint16_t capacity() { return SIZE; }

    frame_type* acquire() {
        frame_type* result = nullptr;
        auto x = taskENTER_CRITICAL_FROM_ISR();
        if (!free_list_.empty()) {
            result = &free_list_.front();
            free_list_.pop_front();
        }
        taskEXIT_CRITICAL_FROM_ISR(x);
        return result;
    }

    void add_ref(frame_type* frame) {
        auto x = taskENTER_CRITICAL_FROM_ISR();
        frame->ref_count_ += 1;
        taskEXIT_CRITICAL_FROM_ISR(x);
    }

    /**
     * Return a frame to the pool.
     *
     * When this drops the last reference, the frame's ACK state is captured
     * into *ack_out before clear() wipes it.  ack_out is only written when an
     * ACK is actually due: the frame asked for one (0x?C ingress) and its last
     * transmit result was SENT.  A CSMA timeout, an aborted encode, a
     * protocol-violation drop, or a frame released before any modulator saw it
     * all leave tx_result != SENT, so they post nothing -- with no code at the
     * call site and no edit needed when a new release path appears.
     *
     * A digipeater reference delays the capture to the final release, so the
     * ACK still fires exactly once.
     */
    void release(frame_type* frame, TxAck* ack_out = nullptr) {
        auto x = taskENTER_CRITICAL_FROM_ISR();
        if (--frame->ref_count_ == 0)
        {
            if (ack_out and frame->kiss_ack_req()
                and frame->tx_result() == TxResult::SENT)
            {
                *ack_out = TxAck{true, frame->kiss_ack(0), frame->kiss_ack(1),
                    frame->port()};
            }
            frame->clear();
            free_list_.push_back(*frame);
        }
        taskEXIT_CRITICAL_FROM_ISR(x);
    }
};

typedef buffer::Pool<48> FrameSegmentPool;  // 12K buffer of frames;

extern FrameSegmentPool frameSegmentPool;

typedef Frame<FrameSegmentPool, &frameSegmentPool> IoFrame;
typedef FramePool<IoFrame, 48> IoFramePool;

IoFramePool& ioFramePool(void);

/**
 * This is needed to work around a major defect in the GCC 5.2.0 compiler
 * that causes functions using ioFramePool().release(frame) to use an
 * extremely large amount of stack space (4-6K vs. 24 bytes).
 *
 * This function merely acts as a compiler firewall to the stack usage.
 * It's own stack usage is minimal even though it is making the same call.
 *
 * @param frame
 */
void release(IoFrame* frame);
void add_ref(IoFrame* frame);

// Record a terminal TX result and hand the frame to its completion queue (if
// any).  The caller still owns the queue reference and must release() it.
inline void finish_tx(IoFrame* frame, TxResult result)
{
    frame->tx_result(result);
    auto q = frame->tx_completion_queue();
    if (q) {
        osMessagePut(q, reinterpret_cast<uintptr_t>(frame), 0);
    }
}

IoFrame* acquire(void);
IoFrame* acquire_wait(void);

/**
 * Acquire a frame without blocking.  Returns nullptr when the pool is
 * empty.  Use this where spinning would be worse than dropping the frame
 * (e.g. the M17 stream path, which still holds the host frame while it
 * needs an air frame).
 */
IoFrame* try_acquire(void);

}}} // mobilinkd::tnc::hdlc
