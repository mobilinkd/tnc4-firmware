// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.
//
// Host-side tests for coalescing audio UPDATE_SETTINGS / stream requests.

#include "AudioRequestState.hpp"

#include <cstdio>
#include <cstdlib>

namespace {

int failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
            ++failures;                                                      \
        }                                                                    \
    } while (0)

constexpr uint32_t STREAM_MSG = 3;

void test_update_pending_and_active_coalesce()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    CHECK(state.request_update());            // must post one message
    CHECK(state.update_dirty);
    CHECK(state.update_pending);
    CHECK(!state.request_update());           // already pending: no extra post
    CHECK(!state.should_start_update());

    state.begin_update();                     // message consumed
    CHECK(!state.update_pending);
    CHECK(state.update_active);
    CHECK(!state.update_dirty);
    CHECK(!state.should_start_update());

    // Settings change while calibration is running: mark dirty, no extra post.
    CHECK(!state.request_update());
    CHECK(state.update_dirty);
    CHECK(state.update_active);

    state.end_update();                       // pass complete; dirty survives
    CHECK(!state.update_active);
    CHECK(state.update_dirty);
    CHECK(state.should_start_update());       // main loop may start another pass

    state.begin_update();
    CHECK(state.update_active);
    CHECK(!state.update_dirty);
    state.end_update();
    CHECK(!state.should_start_update());
}

void test_update_post_failure_retries_from_loop()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    CHECK(state.request_update());
    state.update_post_failed();               // queue was full, no message sent
    CHECK(state.update_pending == false);
    CHECK(state.update_dirty);
    CHECK(state.should_start_update());

    state.begin_update();
    CHECK(state.update_active);
    CHECK(!state.should_start_update());
    state.end_update();
    CHECK(!state.should_start_update());
}

void test_stream_coalesces_and_resumes_after_update()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    CHECK(state.request_stream());
    CHECK(state.stream_requested);
    CHECK(state.stream_pending);
    CHECK(!state.should_start_stream());
    CHECK(!state.request_stream());           // already pending
    const uint32_t token = state.stream_token(STREAM_MSG);

    CHECK(state.consume_stream_message(token >> 8));
    CHECK(!state.stream_pending);
    CHECK(state.stream_active);
    CHECK(!state.stream_requested);
    CHECK(!state.should_start_stream());

    // A second setting change while streaming marks stream resume but does not
    // queue another stream message.
    CHECK(state.request_update());
    CHECK(!state.request_stream());
    CHECK(state.stream_resume);
    CHECK(!state.should_start_stream());

    state.end_stream();
    CHECK(!state.stream_active);
    CHECK(state.stream_requested);            // resume after the update
    CHECK(state.should_start_stream());

    CHECK(state.begin_stream());
    CHECK(state.stream_active);
    CHECK(!state.stream_requested);
    state.end_stream();
    CHECK(!state.should_start_stream());
}

void test_stop_before_stream_request_does_not_cancel_it()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    // [IDLE, STREAM]: the stop is posted first, then a stream request arrives.
    state.note_stream_stop();
    CHECK(state.request_stream());
    const uint32_t token = state.stream_token(STREAM_MSG);
    CHECK(state.consume_stream_message(token >> 8));
    CHECK(state.stream_active);
    state.end_stream();
}

void test_stream_before_stop_is_cancelled()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    // [STREAM, IDLE]: request first, stop posted second.
    CHECK(state.request_stream());
    const uint32_t token = state.stream_token(STREAM_MSG);
    state.note_stream_stop();
    CHECK(!state.stream_requested);
    CHECK(!state.consume_stream_message(token >> 8));
    CHECK(!state.stream_pending);
    CHECK(!state.should_start_stream());
}

void test_old_token_does_not_cancel_new_stream_request()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    // [STREAM1, DEMODULATOR, STREAM2]: old token is stale; the new request has
    // a fresh sequence and its token still starts after the stop command.
    CHECK(state.request_stream());
    const uint32_t old_token = state.stream_token(STREAM_MSG);
    state.note_stream_stop();

    CHECK(state.request_stream());
    const uint32_t new_token = state.stream_token(STREAM_MSG);
    CHECK(new_token != old_token);

    CHECK(!state.consume_stream_message(old_token >> 8));
    CHECK(state.stream_pending);
    CHECK(state.stream_requested);
    CHECK(state.consume_stream_message(new_token >> 8));
    CHECK(state.stream_active);
    state.end_stream();
}

void test_stop_cancels_resume()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    CHECK(state.request_stream());
    const uint32_t token = state.stream_token(STREAM_MSG);
    CHECK(state.consume_stream_message(token >> 8));
    CHECK(state.stream_active);

    CHECK(!state.request_stream());           // resume requested while active
    CHECK(state.stream_resume);
    state.note_stream_stop();                 // stop posted after the request
    CHECK(!state.stream_resume);
    state.end_stream();
    CHECK(!state.should_start_stream());
}

void test_post_failure_retries_from_loop()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    CHECK(state.request_stream());
    const uint32_t token = state.stream_token(STREAM_MSG);
    state.stream_post_failed();
    CHECK(!state.stream_pending);
    CHECK(state.stream_requested);
    CHECK(state.should_start_stream());
    CHECK(state.has_unposted_work());        // demodulator loop must yield

    // Retry without a queued token can use the same sequence.
    CHECK(state.request_stream());
    CHECK(state.stream_token(STREAM_MSG) == token);
    CHECK(state.stream_pending);
    CHECK(!state.has_unposted_work());
    CHECK(state.consume_stream_message(token >> 8));
    state.end_stream();
}

void test_update_post_failure_is_visible_to_running_mode()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    CHECK(state.request_update());
    state.update_post_failed();
    CHECK(state.has_unposted_work());
    state.begin_update();
    CHECK(!state.has_unposted_work());
    state.end_update();
}

void test_stream_sequence_rollover()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;
    state.stream_seq = AudioRequestState::STREAM_SEQ_MASK;

    CHECK(state.request_stream());
    const uint32_t token = state.stream_token(STREAM_MSG);
    CHECK((token >> 8) == 0);                 // packed 24-bit sequence wrapped
    CHECK(state.consume_stream_message(token >> 8));
    CHECK(state.stream_active);
    state.end_stream();
}

void test_rx_resumes_after_failed_settings_retry()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;
    state.select_rx();                        // DEMODULATOR command processed

    CHECK(state.request_update());
    state.update_post_failed();
    CHECK(state.rx_selected);
    CHECK(state.has_unposted_work());
    CHECK(!state.should_resume_rx());         // calibration runs first

    state.begin_update();                     // outer loop runs calibration
    CHECK(!state.has_unposted_work());
    state.end_update();
    CHECK(state.should_resume_rx());          // RX restores without a command
}

void test_newer_stop_or_stream_overrides_rx_restore()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState stopped;
    stopped.select_rx();
    CHECK(stopped.request_update());
    stopped.update_post_failed();
    stopped.note_stream_stop();               // newer IDLE posted
    stopped.begin_update();
    stopped.end_update();
    CHECK(!stopped.rx_selected);
    CHECK(!stopped.should_resume_rx());

    AudioRequestState streamed;
    streamed.select_rx();
    CHECK(streamed.request_update());
    streamed.update_post_failed();
    CHECK(streamed.request_stream());         // newer STREAM
    CHECK(!streamed.rx_selected);
    streamed.begin_update();
    streamed.end_update();
    CHECK(!streamed.should_resume_rx());
}

void test_older_demod_and_idle_dispatch_preserves_newer_fallback()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    // TX completion post fails while the queue already holds older
    // [DEMODULATOR, IDLE] entries.  The fallback is newer than both.
    state.request_demod_fallback();

    // Dispatch older DEMODULATOR then older IDLE.
    state.select_rx();
    CHECK(state.demod_fallback);              // older DEMOD must not clear it
    state.deselect_rx();
    CHECK(!state.rx_selected);
    CHECK(state.demod_fallback);              // older IDLE must not clear it

    // Queue drained: apply the fallback and RX resumes.
    CHECK(state.take_demod_fallback());
    CHECK(state.rx_selected);
    CHECK(!state.demod_fallback);
    CHECK(state.should_resume_rx());

    // Opposite order: a newer IDLE or stream request clears the fallback.
    AudioRequestState newer_idle;
    newer_idle.request_demod_fallback();
    newer_idle.note_stream_stop();
    CHECK(!newer_idle.demod_fallback);
    CHECK(!newer_idle.should_resume_rx());

    AudioRequestState newer_stream;
    newer_stream.request_demod_fallback();
    newer_stream.request_stream();
    CHECK(!newer_stream.demod_fallback);
    CHECK(!newer_stream.rx_selected);
    CHECK(!newer_stream.should_resume_rx());
}

void test_demod_fallback_from_failed_isr_post()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;
    state.request_demod_fallback();
    CHECK(state.demod_fallback);
    CHECK(state.has_unposted_work());
    CHECK(state.take_demod_fallback());
    CHECK(state.rx_selected);
    CHECK(!state.demod_fallback);
    CHECK(state.should_resume_rx());

    AudioRequestState streamed;
    streamed.request_demod_fallback();
    CHECK(streamed.request_stream());         // newer stream overrides fallback
    CHECK(!streamed.demod_fallback);

    AudioRequestState stopped;
    stopped.request_demod_fallback();
    stopped.note_stream_stop();               // newer stop overrides fallback
    CHECK(!stopped.demod_fallback);
}

} // namespace

int main()
{
    test_update_pending_and_active_coalesce();
    test_update_post_failure_retries_from_loop();
    test_stream_coalesces_and_resumes_after_update();
    test_stop_before_stream_request_does_not_cancel_it();
    test_stream_before_stop_is_cancelled();
    test_old_token_does_not_cancel_new_stream_request();
    test_stop_cancels_resume();
    test_post_failure_retries_from_loop();
    test_update_post_failure_is_visible_to_running_mode();
    test_stream_sequence_rollover();
    test_rx_resumes_after_failed_settings_retry();
    test_newer_stop_or_stream_overrides_rx_restore();
    test_older_demod_and_idle_dispatch_preserves_newer_fallback();
    test_demod_fallback_from_failed_isr_post();

    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return EXIT_FAILURE;
    }
    std::printf("all audio request state tests passed\n");
    return EXIT_SUCCESS;
}
