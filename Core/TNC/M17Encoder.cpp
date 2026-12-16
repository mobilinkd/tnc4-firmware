// Copyright 2015-2021 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#include "M17Encoder.h"
#include "HdlcFrame.hpp"
#include "Modulator.hpp"
#include "ModulatorTask.hpp"
#include "KissHardware.hpp"
#include "DCD.h"
#include "Golay24.h"
#include "Trellis.h"
#include "M17.h"
#include "AudioInput.hpp"

#include "stm32l4xx_hal.h"
#include <algorithm>
#include <array>
#include <cstdint>

static uint32_t encoderTaskBuffer[ 256 ];
static osStaticThreadDef_t encoderTaskControlBlock;
static uint8_t m17EncoderInputQueueBuffer[ 3 * sizeof( uint32_t ) ];
static osStaticMessageQDef_t m17EncoderInputQueueControlBlock;
static uint8_t m17EncoderOutputQueueBuffer[ 3 * sizeof( uint32_t ) ];
static osStaticMessageQDef_t m17EncoderOutputQueueControlBlock;

static osMessageQId m17EncoderInputQueueHandle;
static osMessageQId m17EncoderOutputQueueHandle;

extern RNG_HandleTypeDef hrng;
extern IWDG_HandleTypeDef hiwdg;

namespace mobilinkd
{

using mobilinkd::tnc::tx_abort_generation;
using mobilinkd::tnc::tx_aborted;

void drain_m17_encoder_input_queue()
{
    if (!m17EncoderInputQueueHandle) return;

    constexpr size_t QUEUE_DEPTH = 3;
    void* items[QUEUE_DEPTH];
    tnc::hdlc::IoFrame* stale[QUEUE_DEPTH];
    size_t count = 0;
    size_t stale_count = 0;

    // Hold the critical section across pop/reinsert so a producer cannot refill
    // a freed slot before live frames are put back in FIFO order.
    auto x = taskENTER_CRITICAL_FROM_ISR();
    while (count < QUEUE_DEPTH) {
        osEvent evt = osMessageGet(m17EncoderInputQueueHandle, 0);
        if (evt.status != osEventMessage) break;
        items[count++] = evt.value.p;
    }
    for (size_t i = 0; i != count; ++i) {
        auto frame = static_cast<tnc::hdlc::IoFrame*>(items[i]);
        if (!frame) continue;
        if (tx_aborted(frame->tx_generation())) {
            if (stale_count < QUEUE_DEPTH) stale[stale_count++] = frame;
            continue;
        }
        osMessagePut(m17EncoderInputQueueHandle,
            reinterpret_cast<uint32_t>(items[i]), 0);
    }
    taskEXIT_CRITICAL_FROM_ISR(x);

    for (size_t i = 0; i != stale_count; ++i) {
        tnc::hdlc::finish_tx(stale[i], tnc::hdlc::TxResult::ABORTED);
        tnc::hdlc::release(stale[i]);
    }
}

constexpr int8_t bits_to_symbol(uint8_t bits)
{
    switch (bits)
    {
    case 0: return 1;
    case 1: return 3;
    case 2: return -1;
    case 3: return -3;
    }
    return 0;
}

M17Encoder::M17Encoder(osMessageQId input)
: input_queue(input)
{
    #pragma GCC diagnostic push
    #pragma GCC diagnostic ignored "-Wwrite-strings"    // cmsis-os is not const-correct.

    osMessageQStaticDef(m17EncoderInputQueue, 3, uint32_t, m17EncoderInputQueueBuffer, &m17EncoderInputQueueControlBlock);
    m17EncoderInputQueueHandle = osMessageCreate(osMessageQ(m17EncoderInputQueue), NULL);
    osMessageQStaticDef(m17EncoderOutputQueue, 3, uint32_t, m17EncoderOutputQueueBuffer, &m17EncoderOutputQueueControlBlock);
    m17EncoderOutputQueueHandle = osMessageCreate(osMessageQ(m17EncoderOutputQueue), NULL);
    osThreadStaticDef(encoderTask, M17Encoder::encoderTask, osPriorityNormal,
        0, 256, encoderTaskBuffer, &encoderTaskControlBlock);

    #pragma GCC diagnostic pop

    encoderTaskHandle = osThreadCreate(osThread(encoderTask), this);
    osThreadSuspend(encoderTaskHandle);
    src.fill(0xff);
    dest.fill(0xff);
}

M17Encoder::~M17Encoder() {}

void M17Encoder::run()
{
    using tnc::hdlc::IoFrame;
    using tnc::hdlc::release;

    state = State::IDLE;

    osThreadResume(encoderTaskHandle);

    auto start = osKernelSysTick();
    int32_t delay_ms = 0;

    state = State::IDLE;

    while (state != State::INACTIVE)
    {
        osEvent evt = osMessageGet(input_queue, osWaitForever);
        if (evt.status == osEventMessage)
        {
            // Changing encoders when nullptr is received.
            if (evt.value.p == nullptr)
            {
                state = State::INACTIVE;
                break;
            }
            auto frame = static_cast<IoFrame*>(evt.value.p);
            frame_generation_ = frame->tx_generation();
            // Dispatch on the KISS ingress port (command byte high nibble),
            // not on source(): source() is the RF-origin flag / RX frame tag
            // and shares bits with RF_DATA.  A frame with no ingress port (off
            // the air, or built internally) reads as port 0 = basic packet.
            switch (frame->port())
            {
            case 0x00: // Basic packet data
                delay_ms = ((frame->size() / 25) + 1) * 40;
                start = osKernelSysTick();
                process_packet(frame, FrameType::BASIC_PACKET);
                break;
            case 0x01: // Encapsulated packet data
                delay_ms = (frame->size() / 25) * 40;
                start = osKernelSysTick();
                process_packet(frame, FrameType::FULL_PACKET);
                break;
            case 0x02: // Voice stream
                {
                    // Charge the lookahead only for a frame that actually reached
                    // the queue.  A dropped frame must not buy itself time before
                    // the keep-alive handling runs, and a fresh LSF that failed to
                    // queue leaves the encoder IDLE -- there is no stream to
                    // protect and no keep-alive to send, so the stream-start
                    // budget would be spent for nothing.  delay_ms == 0 keeps the
                    // following peek non-blocking, so already-queued work is
                    // still noticed.
                    const bool was_back2back = back2back;
                    start = osKernelSysTick();
                    bool queued = process_stream(frame, FrameType::VOICE_STREAM);
                    if (was_back2back)
                    {
                        if (queued) delay_ms += 40;
                    }
                    else
                    {
                        delay_ms = queued
                            ? 80 + tnc::kiss::settings().txdelay * 10
                            : 0;
                    }
                }
                break;
            default:
                // Unknown selector: report it (internal only -- under
                // "no ACK on drop" the host sees nothing) rather than
                // releasing silently.
                WARN("M17 unknown KISS port %u; dropping frame",
                    static_cast<unsigned>(frame->port()));
                notify_completion(frame, tnc::hdlc::TxResult::ABORTED);
                release(frame);
            }

            if (tx_aborted(frame_generation_)) {
                state = State::IDLE;
                back2back = false;
                delay_ms = 0;
                continue;
            }

            evt = osMessagePeek(input_queue, delay_ms);
            if (tx_aborted(frame_generation_)) {
                state = State::IDLE;
                back2back = false;
                delay_ms = 0;
                continue;
            }
            // auto num_msgs = osMessageWaiting(input_queue);
            back2back = (evt.status == osEventMessage);
            if (!back2back)
            {
                if (state != State::IDLE)
                {
                    WARN("Timed out waiting for packet (%lums).", delay_ms);
                    size_t counter = 5;
                    do {
                        if (!send_link_setup()) WARN("M17 keep-alive LSF failed; retrying");
                        evt = osMessagePeek(input_queue, 40);
                    } while (evt.status != osEventMessage && --counter != 0);

                    if (evt.status != osEventMessage) {
                        state = State::IDLE;
                        WARN("Timed out waiting for packet.");
                    }
                }
                delay_ms = 0;
            }
            else
            {
                int duration = osKernelSysTick() - start;
                if (duration >= delay_ms) delay_ms = 0;
                else delay_ms -= duration;
                INFO("Slack time = %lums", delay_ms);
            }
        }
    }

    osThreadSuspend(encoderTaskHandle);
}

/**
 *
 * @param frame is the frame to transmit. Ownership has been transferred
 *  and this function is responsible for either transferring ownership
 *  downstream or releasing it.
 * @param type is whether this is a basic packet or encapsulated packet.
 */
void M17Encoder::process_packet(tnc::hdlc::IoFrame* frame, FrameType type)
{
    using namespace mobilinkd::tnc::kiss;
    using tnc::hdlc::release;

    if (tx_aborted(frame_generation_)) {
        notify_completion(frame, tnc::hdlc::TxResult::ABORTED);
        release(frame);
        return;
    }

    // Spec 2.9: an optional 30-byte LSF followed by up to 823 bytes of packet
    // data, in at most 33 packet frames.  Anything outside that range cannot be
    // represented on the air, so drop it rather than send a truncated packet.
    //
    // A complete() frame already carries its two FCS bytes and will not get
    // another pair, so its payload is two bytes shorter than its buffer.  Check
    // the payload the sender will encode, not the raw buffer length, or a
    // maximum-size frame arriving complete is rejected and a frame of nothing
    // but FCS passes the minimum.
    const size_t lsf_size = (type == FrameType::FULL_PACKET) ? m17::LSF_SIZE : 0;
    const size_t payload_size = frame->size() - (frame->complete() ? 2 : 0);
    if (!m17::packet_size_ok(payload_size, lsf_size))
    {
        WARN("M17 packet size %u out of range", static_cast<unsigned>(frame->size()));
        notify_completion(frame, tnc::hdlc::TxResult::ABORTED);
        release(frame);
        return;
    }

    bool ok = true;
    switch (state)
    {
    case State::IDLE:
        if (!back2back) // Do CSMA and preamble?
        {
            if (!settings().duplex) // Only do CSMA in half-duplex mode.
            {
                if (!do_csma())     // Wait for channel to clear.
                {
                    notify_completion(frame,
                        tx_aborted(frame_generation_)
                            ? tnc::hdlc::TxResult::ABORTED
                            : tnc::hdlc::TxResult::CSMA_TIMEOUT);
                    release(frame);
                    WARN("Could not send frame; channel busy.");
                    return;
                }
            }

            // Preamble failure is logged and tolerated: the LSF
            // sync burst still acquires.
            if (!send_preamble()) WARN("M17 preamble failed; continuing");
        }
        create_link_setup(frame, type);
        ok = send_link_setup(); // LSF failure is fatal: skip packet body.
        if (ok)
        {
            if (type == FrameType::BASIC_PACKET)
                ok = send_basic_packet(frame);
            else
                ok = send_full_packet(frame);
        }
        break;
    case State::ACTIVE:
        // Protocol violation.
        WARN("Protocol violation -- packet received while stream active.");
        state = State::IDLE;
        ok = false;
        break;
    default:
        ERROR("M17 encoder bad state");
        ok = false;
    }
    bool aborted = tx_aborted(frame_generation_);
    notify_completion(frame, (ok && !aborted) ? tnc::hdlc::TxResult::SENT
                                               : tnc::hdlc::TxResult::ABORTED);
    release(frame);
}

bool M17Encoder::process_stream(tnc::hdlc::IoFrame* frame, FrameType type)
{
    using namespace mobilinkd::tnc::kiss;
    using tnc::hdlc::release;

    if (tx_aborted(frame_generation_)) {
        notify_completion(frame, tnc::hdlc::TxResult::ABORTED);
        release(frame);
        return false;
    }

    switch (state)
    {
    case State::IDLE:
        if (frame->size() == m17::LSF_SIZE)    // Ignore anything but a 30-byte LSF.
        {
            // todo: check for stream frame type.
            // Preamble failure is logged and tolerated (see process_packet).
            if (!back2back && !send_preamble()) WARN("M17 preamble failed; continuing");
            create_link_setup(frame, type);
            // Queue the LSF first, then report the real result and release the
            // host frame.  Enter ACTIVE only when the LSF made it out; the old
            // order reported SENT before the LSF was even attempted.
            bool ok = send_link_setup();
            bool aborted = tx_aborted(frame_generation_);
            notify_completion(frame, (ok && !aborted) ? tnc::hdlc::TxResult::SENT
                                                      : tnc::hdlc::TxResult::ABORTED);
            release(frame);
            if (ok && !aborted) state = State::ACTIVE;
            return ok && !aborted;
        } else {
            WARN("Unexpected LSF frame size = %u", frame->size());
            // Dropped, not transmitted: report it so an ACK-mode host is not
            // left waiting for a timeout.  ABORTED is internal only -- under
            // "no ACK on drop" it posts no host-visible failure, so the host
            // still relies on its own timeout.
            notify_completion(frame, tnc::hdlc::TxResult::ABORTED);
            release(frame);
            return false;
        }
    case State::ACTIVE:
        {
            bool ok = true;
            if (frame->size() == 24)
            {
                ok = send_stream(frame, type);  // Leaves the host frame alone.
            }
            else if (frame->size() == 26)
            {
                // Old-style frame with trailing CRC.
                ok = frame->resize(24) && send_stream(frame, type);
            }
            else
            {
                WARN("Unexpected AUDIO frame size = %u", frame->size());
                ok = false;
            }
            bool aborted = tx_aborted(frame_generation_);
            notify_completion(frame, (ok && !aborted) ? tnc::hdlc::TxResult::SENT
                                                      : tnc::hdlc::TxResult::ABORTED);
            release(frame);
            return ok && !aborted;
        }
    case State::INACTIVE:
        // The encoder is stopping; the frame will never be transmitted.
        // Report ABORTED (internal only: under "no ACK on drop" the host sees
        // nothing and relies on its own timeout) rather than dropping it
        // silently.
        notify_completion(frame, tnc::hdlc::TxResult::ABORTED);
        release(frame);
        return false;
    }

    // Unreachable: every State is handled above.  Kept so a corrupt state value
    // reports a dropped frame rather than falling off the end.
    notify_completion(frame, tnc::hdlc::TxResult::ABORTED);
    release(frame);
    return false;
}

// Fold push_back() results: false if any byte could not be stored
// (chunk pool exhausted).  Callers must not queue a short frame.
template <typename CONTAINER>
static bool append(mobilinkd::tnc::hdlc::IoFrame* frame, const CONTAINER& c)
{
    bool ok = true;
    for (auto v : c)
    {
        if (!frame->push_back(v)) ok = false;
    }
    return ok;
}

// Queue an internal air frame to the encoder task.  On failure the
// frame is released here and false is returned.
bool M17Encoder::queue_air_frame(tnc::hdlc::IoFrame* frame, const char* what)
{
    frame->tx_generation(frame_generation_);
    if (tx_aborted(frame_generation_)) {
        tnc::hdlc::release(frame);
        WARN("M17 TX aborted before %s", what);
        return false;
    }
    auto status = osMessagePut(
        m17EncoderInputQueueHandle,
        reinterpret_cast<uint32_t>(frame),
        osWaitForever);
    if (status != osOK)
    {
        tnc::hdlc::release(frame);
        WARN("M17 failed to send %s", what);
        return false;
    }
    if (tx_aborted(frame_generation_)) {
        drain_m17_encoder_input_queue();
        return false;
    }
    return true;
}

bool M17Encoder::send_preamble()
{
    // Non-blocking: this runs in modulatorTask at AboveNormal, while the task
    // that recycles air frames (encoderTask) is Normal.  osThreadYield() cannot
    // hand the CPU to a lower-priority task, so blocking here on an empty pool
    // would wedge the firmware rather than wait for a frame to come back.
    auto frame = tnc::hdlc::try_acquire();
    if (frame == nullptr)
    {
        WARN("M17 frame pool empty; dropping preamble");
        return false;
    }
    bool ok = true;
    for (size_t i = 0; i != 48; ++i)
    {
        if (!frame->push_back(0x77)) ok = false;
    }
    if (!ok)
    {
        tnc::hdlc::release(frame);
        WARN("M17 failed to build preamble");
        return false;
    }
    return queue_air_frame(frame, "preamble");
}

bool M17Encoder::send_link_setup()
{
    m17_frame.fill(0);

    // Non-blocking for the same reason as send_preamble(): see there.  In the
    // stream-start path this matters most, because A1's reordering keeps the
    // host frame's descriptor and chunk live until after the LSF is queued.
    auto frame = tnc::hdlc::try_acquire();
    if (frame == nullptr)
    {
        WARN("M17 frame pool empty; dropping LSF");
        return false;
    }

    // Encoder, puncture, interleave & randomize.
    auto encoded = conv_encode(current_lsf);
    puncture_bytes(encoded, m17_frame, P1);
    interleaver.interleave(m17_frame);
    randomizer(m17_frame);
    bool ok = append(frame, m17::LSF_SYNC);
    ok = append(frame, m17_frame) && ok;
    if (!ok)
    {
        tnc::hdlc::release(frame);
        WARN("M17 failed to build LSF");
        return false;
    }
    return queue_air_frame(frame, "LSF");
}

bool M17Encoder::send_basic_packet(tnc::hdlc::IoFrame* frame)
{
    std::array<uint8_t, m17::PACKET_CHUNK_SIZE + 1> packet_frame;

    // Repeat the process_packet() limits in the sender so a direct caller
    // cannot bypass them.  Checked before add_fcs() or any iterator advance.
    // Basic mode needs at least one payload byte and at most 823.  A frame that
    // is already complete() keeps its FCS, so exclude it from the payload size.
    const size_t payload_size = frame->size() - (frame->complete() ? 2 : 0);
    if (!m17::packet_size_ok(payload_size, 0))
    {
        WARN("M17 basic packet size %u out of range", frame->size());
        return false;
    }

    if (!frame->complete() && !frame->add_fcs()) return false;

    uint8_t frame_number = 0;
    auto it = frame->begin();
    size_t i = 0;
    while (it != frame->end())
    {
        size_t len = std::min(size_t(frame->size()) - i, m17::PACKET_CHUNK_SIZE);
        auto start = it;
        std::advance(it, static_cast<std::ptrdiff_t>(len));
        bool last = (it == frame->end());
        // Spec 2.9.1: a non-final frame carries a 5-bit index 0..31, so index
        // 32 would read as EOF and truncate the packet.  A transmission is at
        // most 33 frames (823 payload bytes + 2 FCS = 33 x 25), so this can
        // only trip for a caller that bypassed the size guard above.
        if (!last && frame_number >= m17::MAX_PACKET_FRAMES - 1) return false;
        // Zero pads a short final chunk; see m17::build_packet_chunk().
        m17::build_packet_chunk(packet_frame, start, it, len, frame_number, last);
        if (!send_packet_frame(packet_frame)) return false;
        frame_number += 1;
        i += len;
    }
    return true;
}

bool M17Encoder::send_full_packet(tnc::hdlc::IoFrame* frame)
{
    std::array<uint8_t, m17::PACKET_CHUNK_SIZE + 1> packet_frame;

    // Full mode carries the 30-byte LSF first, so it needs more than 30 bytes
    // and at most 823 bytes of payload after it.  Checked before add_fcs() or
    // any iterator advance.  A frame that is already complete() keeps its FCS,
    // so exclude it from the payload size.
    const size_t payload_size = frame->size() - (frame->complete() ? 2 : 0);
    if (!m17::packet_size_ok(payload_size, m17::LSF_SIZE))
    {
        WARN("M17 full packet size %u out of range", frame->size());
        return false;
    }

    if (!frame->complete() && !frame->add_fcs()) return false;

    uint8_t frame_number = 0;
    auto it = frame->begin();
    size_t i = m17::LSF_SIZE;        // First 30 bytes are the link setup frame.
    std::advance(it, static_cast<std::ptrdiff_t>(i));
    while (it != frame->end())
    {
        size_t len = std::min(size_t(frame->size()) - i, m17::PACKET_CHUNK_SIZE);
        auto start = it;
        std::advance(it, static_cast<std::ptrdiff_t>(len));
        bool last = (it == frame->end());
        // See send_basic_packet(): a non-final index of 32 is never legal.
        if (!last && frame_number >= m17::MAX_PACKET_FRAMES - 1) return false;
        // Zero pads a short final chunk; see m17::build_packet_chunk().
        m17::build_packet_chunk(packet_frame, start, it, len, frame_number, last);
        if (!send_packet_frame(packet_frame)) return false;
        frame_number += 1;
        i += len;
    }
    return true;
}

bool M17Encoder::send_packet_frame(
    const std::array<uint8_t, m17::PACKET_CHUNK_SIZE + 1>& packet_frame)
{
    // Encoder, puncture, interleave & randomize.
    auto encoded = conv_encode(packet_frame, 206);
    puncture_bytes(encoded, m17_frame, P3);
    interleaver.interleave(m17_frame);
    randomizer(m17_frame);

    // Non-blocking for the same reason as send_preamble(): see there.
    auto frame = tnc::hdlc::try_acquire();
    if (frame == nullptr)
    {
        WARN("M17 frame pool empty; dropping packet frame");
        return false;
    }

    bool ok = append(frame, m17::PACKET_SYNC);
    ok = append(frame, m17_frame) && ok;
    if (!ok)
    {
        tnc::hdlc::release(frame);
        WARN("M17 failed to build packet frame");
        return false;
    }
    return queue_air_frame(frame, "packet frame");
}

bool M17Encoder::send_stream(tnc::hdlc::IoFrame* frame, FrameType)
{
    using tnc::hdlc::release;

    // The host frame is only read here.  process_stream() keeps ownership and
    // releases it once the air frame has been queued, so a 24-byte voice frame
    // returns its chunk to the pool immediately instead of after ~40ms of
    // modulator output.
    if (frame->size() < 6 || frame->size() - 6 != 18)
    {
        WARN("M17 stream frame size %u out of range", frame->size());
        return false;
    }
    // Construct LICH.
    auto it = frame->begin();
    std::advance(it, 6);
    std::array<uint8_t, 6> segment; // LICH is 6 bytes, 48 bits.
    std::copy(frame->begin(), it, segment.begin());
    auto lich = make_lich_segment(segment);     // Golay encode.
    auto fit = std::copy(lich.begin(), lich.end(), m17_frame.begin());

    // Encode &  puncture
    std::array<uint8_t, 18> data;
    std::copy(it, frame->end(), data.begin());

    // EOS is host data: the 16-bit stream frame number is host-owned and is
    // never generated or validated here -- only its MSB (the end-of-stream
    // flag) is inspected, to decide whether to append EOT_SYNC.
    bool eos = (data[0] & 0x80) != 0;

    auto encoded = conv_encode(data);
    puncture_bytes(encoded, stream_payload, P2);
    std::copy(stream_payload.begin(), stream_payload.end(), fit); // Copy after LICH.

    interleaver.interleave(m17_frame);  // Interleave entire frame.
    randomizer(m17_frame);              // Randomize entire frame.

    // A dedicated air frame.  Non-blocking: the host frame is still held, so
    // waiting for the pool here would spin the encoder at Normal priority
    // while audioInputTask and modulatorTask (both AboveNormal) run and the
    // KISS parsers keep allocating.  Drop and report instead.
    auto air = tnc::hdlc::try_acquire();
    bool queued = false;
    if (air == nullptr)
    {
        WARN("M17 frame pool empty; dropping stream frame");
    }
    else if (!append(air, m17::STREAM_SYNC)
        || !append(air, m17_frame)
        || (eos && !append(air, m17::EOT_SYNC)))
    {
        release(air);
        WARN("M17 failed to build stream frame");
    }
    else
    {
        queued = queue_air_frame(air, "stream frame");
    }

    // The stream is over on this side as soon as EOS was seen, whether or not
    // the final frame reached the queue.  Entering IDLE lets the next LSF
    // start a new stream; a queue failure is reported to the caller (ABORTED)
    // rather than swallowed, because the host's next audio frame -- if it
    // sends one instead of an LSF -- will be dropped with no transmission at
    // all.  Leaving the state ACTIVE here would wedge the encoder: the host's
    // next LSF would arrive as an unexpected 30-byte "audio" frame and be
    // rejected forever.
    if (eos) state = State::IDLE;

    return queued;
}

void M17Encoder::create_link_setup(tnc::hdlc::IoFrame* frame, FrameType type)
{
    using namespace mobilinkd::tnc::kiss;

    const LinkSetupFrame::call_t SRC = {'M','B','L','K','D','T','N','C','4',0};

    switch (type)
    {
    case FrameType::BASIC_PACKET:
        {
            current_lsf.fill(0);
            auto src = LinkSetupFrame::encode_callsign(SRC);
            std::copy(src.begin(), src.end(), current_lsf.begin());
            std::fill(current_lsf.begin() + 6, current_lsf.begin() + 12, 0xff);
            current_lsf[13] = 0x02;
            crc.reset();
            for (size_t i = 0; i != 28; ++i) crc(current_lsf[i]);
            auto checksum = crc.get_bytes();
            current_lsf[28] = checksum[0];
            current_lsf[29] = checksum[1];
        }
        break;
    case FrameType::FULL_PACKET:
        // First 30 bytes of frame are the LSF.
        {
            auto it = frame->begin();
            std::advance(it, static_cast<std::ptrdiff_t>(m17::LSF_SIZE));
            std::copy(frame->begin(), it, current_lsf.begin());
            break;
        }
    case FrameType::VOICE_STREAM:
        // The frame is the LSF.
        std::copy(frame->begin(), frame->end(), current_lsf.begin());
        break;
    }
}

/**
 * Encode each LSF segment into a Golay-encoded LICH segment bitstream.
 */
[[gnu::noinline]]
M17Encoder::lich_segment_t M17Encoder::make_lich_segment(
    std::array<uint8_t, 6> segment)
{
    lich_segment_t result;
    uint16_t tmp;
    uint32_t encoded;

    tmp = segment[0] << 4 | ((segment[1] >> 4) & 0x0F);
    encoded = mobilinkd::Golay24::encode24(tmp);
    for (size_t i = 0; i != 24; ++i)
    {
        assign_bit_index(result, i, (encoded & (1 << 23)) != 0);
        encoded <<= 1;
    }

    tmp = ((segment[1] & 0x0F) << 8) | segment[2];
    encoded = mobilinkd::Golay24::encode24(tmp);
    for (size_t i = 24; i != 48; ++i)
    {
        assign_bit_index(result, i, (encoded & (1 << 23)) != 0);
        encoded <<= 1;
    }

    tmp = segment[3] << 4 | ((segment[4] >> 4) & 0x0F);
    encoded = mobilinkd::Golay24::encode24(tmp);
    for (size_t i = 48; i != 72; ++i)
    {
        assign_bit_index(result, i, (encoded & (1 << 23)) != 0);
        encoded <<= 1;
    }

    tmp = ((segment[4] & 0x0F) << 8) | segment[5];
    encoded = mobilinkd::Golay24::encode24(tmp);
    for (size_t i = 72; i != 96; ++i)
    {
        assign_bit_index(result, i, (encoded & (1 << 23)) != 0);
        encoded <<= 1;
    }

    return result;
}


void M17Encoder::update_settings() {}
void M17Encoder::updateModulator() {}

void M17Encoder::stop()
{
    state = State::INACTIVE;
    if (osMessagePut(input_queue, 0, osWaitForever) != osOK)
    {
        CxxErrorHandler();
    }
}

bool M17Encoder::do_csma() {
    // Wait until we can transmit.  If we cannot transmit for 10s
    // drop the frame.

    if (tx_aborted(frame_generation_)) return false;

    if (!dcd()) {
        // Channel is clear... send now.
        return true;
    }

    uint16_t counter = 0;
    uint32_t random = 0;
    while (counter < 1000)
    {
        osDelay(40);    // Slot time for M17 is fixed at 40ms.
        if (tx_aborted(frame_generation_)) return false;

        if ((counter & 3) == 0)
        {
            auto status = HAL_RNG_GenerateRandomNumber(&hrng, &random);
            if (status != HAL_OK)
            {
                WARN("RNG failure code %d", status);
            }
        }

        if (((random & 0xFF) < 63) && !dcd()) return true;

        random >>= 8;   // Might as well use all 32 bits of randomness.

        counter += 1;
    }
    return false;
}

tnc::hdlc::IoFrame* M17Encoder::create_bert_frame() {
    static PRBS9 prbs;

    std::array<uint8_t, 25> bert_frame;

    uint8_t byte = 0;
    size_t j = 0;
    for (size_t i = 0; i != 197; ++i) {
        byte <<= 1;
        byte |= prbs.generate();
        if ((i & 7) == 7) {
            bert_frame[j] = byte;
            j += 1;
            byte = 0;
        }
    }
    byte <<= 3;
    bert_frame[j] = byte;

    // Encoder, puncture, interleave & randomize.
    auto encoded = conv_encode(bert_frame, 197);
    puncture_bytes(encoded, m17_frame, P2);
    interleaver.interleave(m17_frame);
    randomizer(m17_frame);

    auto frame = tnc::hdlc::try_acquire();

    if (frame == nullptr)
    {
        WARN("M17 frame pool empty; dropping BERT frame");
        return nullptr;
    }

    for (auto c : m17::BERT_SYNC) frame->push_back(c);
    for (auto c : m17_frame) frame->push_back(c);

    return frame;
}

/*
 * The encoder task is responsible for feeding symbols to the M17 modulator.
 */
void M17Encoder::encoderTask(void const*)
{
    using tnc::hdlc::IoFrame;
    using tnc::hdlc::release;

    auto& modulator = ::getModulator();

    while (true)
    {
        osEvent evt = osMessageGet(m17EncoderInputQueueHandle, osWaitForever);
        if (evt.status != osEventMessage) continue;

        auto frame = static_cast<IoFrame*>(evt.value.p);
        if (frame->size() == 50)
        {
            INFO("EOT");
        }
        else if (frame->size() != 48)
        {
            WARN("Bad frame size %u", frame->size());
        }

        const uint32_t generation = frame->tx_generation();
        modulator.begin_frame(generation);
        for (uint8_t c : *frame) {
            if (tx_aborted(generation)) break;
            modulator.send(c); // This takes ~40ms.
        }

        release(frame);
    }
}

} // mobilinkd
