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

    CHECK(state.finish_update_pass());        // dirty -> run one more pass
    CHECK(state.update_active);
    CHECK(!state.update_dirty);

    CHECK(!state.finish_update_pass());       // no more changes
    state.end_update();
    CHECK(!state.update_active);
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
    CHECK(!state.finish_update_pass());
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

    CHECK(state.consume_stream_message());    // STREAM message dequeued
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

void test_stream_stops_on_unrelated_command()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    CHECK(state.request_stream());
    CHECK(state.consume_stream_message());
    CHECK(state.stream_active);

    // A POLL or IDLE message makes streamLevels() return; no new stream request
    // was made, so streaming must not restart automatically.
    state.end_stream();
    CHECK(!state.should_start_stream());
}

void test_clear_stream_request_and_post_failure()
{
    using namespace mobilinkd::tnc::audio;

    AudioRequestState state;

    CHECK(state.request_stream());
    state.clear_stream_request();
    CHECK(!state.stream_requested);
    CHECK(!state.stream_pending);
    CHECK(!state.should_start_stream());
    CHECK(!state.consume_stream_message());

    CHECK(state.request_stream());
    state.stream_post_failed();
    CHECK(!state.stream_pending);
    CHECK(state.stream_requested);
    CHECK(state.should_start_stream());
    CHECK(state.begin_stream());
    state.end_stream();
}

} // namespace

int main()
{
    test_update_pending_and_active_coalesce();
    test_update_post_failure_retries_from_loop();
    test_stream_coalesces_and_resumes_after_update();
    test_stream_stops_on_unrelated_command();
    test_clear_stream_request_and_post_failure();

    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return EXIT_FAILURE;
    }
    std::printf("all audio request state tests passed\n");
    return EXIT_SUCCESS;
}
