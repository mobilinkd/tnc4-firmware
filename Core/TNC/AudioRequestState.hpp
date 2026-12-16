// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#pragma once

namespace mobilinkd { namespace tnc { namespace audio {

// Pure coalescing state for audioInputQueue control requests. The firmware
// wrapper in AudioInput.cpp protects every access with a critical section.
struct AudioRequestState
{
    bool update_dirty = false;
    bool update_pending = false;
    bool update_active = false;

    bool stream_requested = false;
    bool stream_pending = false;
    bool stream_active = false;
    bool stream_resume = false;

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

    bool finish_update_pass()
    {
        if (!update_dirty) return false;
        update_dirty = false;
        return true;
    }

    void end_update()
    {
        update_active = false;
    }

    // Returns true if the caller should post one STREAM message.
    bool request_stream()
    {
        if (stream_active) {
            stream_resume = true;
            return false;
        }
        stream_requested = true;
        if (stream_pending) return false;
        stream_pending = true;
        return true;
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

    // Returns true if a queued STREAM message should run now.
    bool consume_stream_message()
    {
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

    void clear_stream_request()
    {
        stream_requested = false;
        stream_pending = false;
        stream_resume = false;
    }
};

}}} // mobilinkd::tnc::audio
