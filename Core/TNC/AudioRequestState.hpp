// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#pragma once

#include <cstdint>

namespace mobilinkd { namespace tnc { namespace audio {

// Pure coalescing state for audioInputQueue control requests. The firmware
// wrapper in AudioInput.cpp protects every access with a critical section.
//
// Stream requests carry a sequence number into their queued message so a stop
// command posted after the request can cancel it without letting the stale
// queued token start a newer request that was posted after the stop.
struct AudioRequestState
{
    bool update_dirty = false;
    bool update_pending = false;
    bool update_active = false;

    bool stream_requested = false;
    bool stream_pending = false;
    bool stream_active = false;
    bool stream_resume = false;
    uint32_t stream_seq = 0;

    // RX/settings ordering.  rx_selected records that demodulation is the
    // selected audio mode so a failed UPDATE_SETTINGS retry can restore it
    // without a new command.  demod_fallback records a failed ISR DEMODULATOR
    // post and is applied by the task loop after older queued commands drain.
    bool rx_selected = false;
    bool demod_fallback = false;

    static constexpr uint32_t STREAM_SEQ_MASK = 0xFFFFFFu;

    // Returns true if the caller should post one UPDATE_SETTINGS message.
    bool request_update()
    {
        update_dirty = true;
        if (update_pending || update_active) return false;
        update_pending = true;
        return true;
    }

    void update_post_failed()
    {
        update_pending = false;
    }

    bool should_start_update() const
    {
        return update_dirty && !update_pending && !update_active;
    }

    void begin_update()
    {
        update_pending = false;
        update_active = true;
        update_dirty = false;
    }

    // End one calibration pass.  Dirty state from a setting changed during the
    // pass is preserved so the main loop can decide whether to run another
    // pass, after checking queued barrier commands.
    void end_update()
    {
        update_active = false;
    }

    // Returns true if the caller should post one STREAM message, encoded with
    // stream_token().  A new request after note_stream_stop() gets a fresh
    // sequence even if an older token is still sitting in the queue.
    bool request_stream()
    {
        // A newer stream command supersedes RX selection and any pending RX
        // restart fallback.
        rx_selected = false;
        demod_fallback = false;
        if (stream_active) {
            stream_resume = true;
            return false;
        }
        if (stream_requested) {
            if (stream_pending) return false;
            stream_pending = true;
            return true;
        }
        stream_requested = true;
        stream_pending = true;
        stream_seq = stream_seq + 1;
        return true;
    }

    uint32_t stream_token(uint32_t message) const
    {
        return ((stream_seq & STREAM_SEQ_MASK) << 8) | (message & 0xFF);
    }

    // True when coalesced work has no queued wake token and must be retried by
    // the outer audio loop.  Running audio modes check this so they cannot
    // strand a failed post until the next external command.
    bool has_unposted_work() const
    {
        return should_start_update() || should_start_stream() || demod_fallback;
    }

    void select_rx()
    {
        // Dispatching an older queued DEMODULATOR must not erase a newer
        // post-TX demod_fallback request; only a newer stop/stream request
        // clears the fallback.
        rx_selected = true;
    }

    void deselect_rx()
    {
        rx_selected = false;
    }

    // A failed post-TX DEMODULATOR wake is retried from task context.
    void request_demod_fallback()
    {
        demod_fallback = true;
    }

    bool take_demod_fallback()
    {
        if (!demod_fallback) return false;
        demod_fallback = false;
        rx_selected = true;
        return true;
    }

    // RX may resume only after higher-priority coalesced retries finish and
    // only if no newer stop/stream command deselected RX.
    bool should_resume_rx() const
    {
        return rx_selected && !demod_fallback && !stream_active
            && !should_start_update() && !should_start_stream();
    }

    void stream_post_failed()
    {
        stream_pending = false;
    }

    bool should_start_stream() const
    {
        return stream_requested && !stream_pending && !stream_active;
    }

    bool begin_stream()
    {
        if (!should_start_stream()) return false;
        stream_active = true;
        stream_requested = false;
        rx_selected = false;
        return true;
    }

    // Returns true if the queued STREAM token belongs to the current request
    // and should start streaming now.
    bool consume_stream_message(uint32_t seq)
    {
        if (seq != (stream_seq & STREAM_SEQ_MASK)) return false;   // stale token
        if (!stream_pending) return false;
        stream_pending = false;
        if (!stream_requested || stream_active) return false;
        stream_active = true;
        stream_requested = false;
        rx_selected = false;
        return true;
    }

    void end_stream()
    {
        stream_active = false;
        if (stream_resume) {
            stream_resume = false;
            stream_requested = true;
        }
    }

    // A stop-like command (IDLE, DEMODULATOR, STOPPED) was posted.  Cancel any
    // stream request made before it; a request posted afterwards gets a new
    // sequence and still starts.  The pending flag is intentionally left alone
    // so an older queued token is retired by its sequence check.
    void note_stream_stop()
    {
        stream_requested = false;
        stream_resume = false;
        // A stop-like command posted now supersedes earlier RX selection and
        // any pending demod fallback.  A DEMODULATOR command posted after this
        // will select RX when it is processed.
        rx_selected = false;
        demod_fallback = false;
    }
};

}}} // mobilinkd::tnc::audio
