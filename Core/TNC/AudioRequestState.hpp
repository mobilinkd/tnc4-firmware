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
        return should_start_update() || should_start_stream();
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
    }
};

}}} // mobilinkd::tnc::audio
