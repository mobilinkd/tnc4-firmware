// Host-side regression test for the M17 packet framing (spec 2.9.1).
//
// Covers the byte-25 metadata encoding used by M17Encoder::send_basic_packet()
// and send_full_packet(): the frame index and EOF/byte-count encoding, the
// 33-frame ceiling, zero padding of the final chunk, wire compatibility with
// the previous (32 + len) << 2 encoding, and the size guard boundaries
// (0/1 and 823/824 payload bytes, 30/31 full-mode bytes).
//
// This is a pure host test: it includes only Core/TNC/M17.h and is not part of
// the firmware image.  Run it with the HostTests preset, from the repository
// root:
//
//   cmake --preset HostTests && cmake --build --preset HostTests
//   ctest --preset HostTests
//
// or, without CMake:
//
//   g++ -std=c++17 -Wall -Wextra -I Core/TNC
//       test/m17_packet_framing_test.cpp -o build/m17_packet_framing_test
//   ./build/m17_packet_framing_test
//
// Prints FAIL lines and exits non-zero on failure.

#include "M17.h"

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

// Walk the framing the encoder loops produce for `frame_size` bytes of frame
// content: payload after any LSF, plus the 2-byte FCS.
void check_framing(size_t frame_size)
{
    using namespace mobilinkd::m17;

    const size_t frames = packet_frame_count(frame_size);
    CHECK(frames >= 1);
    CHECK(frames <= MAX_PACKET_FRAMES);

    size_t remaining = frame_size;

    for (size_t index = 0; index != frames; ++index)
    {
        const size_t len = (remaining < PACKET_CHUNK_SIZE)
            ? remaining : PACKET_CHUNK_SIZE;
        const bool last = (index + 1 == frames);

        const uint8_t meta = packet_metadata(uint8_t(index), len, last);

        if (last)
        {
            // EOF = 1 carries the count of valid bytes, 1..25.
            CHECK(len >= 1);
            CHECK(len <= PACKET_CHUNK_SIZE);
            CHECK((meta & PACKET_EOF) != 0);
            CHECK(((meta >> 2) & 0x1F) == len);
            CHECK(meta == uint8_t(PACKET_EOF | (len << 2)));
            // Wire compatibility with the old encoder, which wrote (32 + len) << 2
            // and relied on bit 7 landing by itself.
            CHECK(meta == uint8_t((32 + len) << 2));
        }
        else
        {
            // EOF = 0 carries the frame index, 0..31.  Index 32 would read as
            // EOF on the air and truncate the packet.
            CHECK((meta & PACKET_EOF) == 0);
            CHECK(size_t((meta >> 2) & 0x1F) == index);
            CHECK(index < 32);
            CHECK(len == PACKET_CHUNK_SIZE);
        }

        remaining -= len;
    }

    CHECK(remaining == 0);
}

void check_max_size()
{
    using namespace mobilinkd::m17;

    // 823 payload bytes plus the 2-byte FCS is exactly 33 x 25, so the final
    // chunk is full and does not exercise the zero-padding path.
    CHECK(MAX_PACKET_DATA + 2 == MAX_PACKET_FRAMES * PACKET_CHUNK_SIZE);
    CHECK(packet_frame_count(MAX_PACKET_DATA + 2) == MAX_PACKET_FRAMES);
    check_framing(MAX_PACKET_DATA + 2);

    // A shorter payload leaves a partial final chunk, which the sender zero
    // pads; only the byte count in the metadata is significant.
    CHECK(packet_frame_count(810 + 2) == MAX_PACKET_FRAMES);
    CHECK((810 + 2) % PACKET_CHUNK_SIZE != 0);
    check_framing(810 + 2);

    // Indices run 0..31 and the final frame carries EOF, so no non-final frame
    // ever carries index 32.
    const size_t frames = packet_frame_count(MAX_PACKET_DATA + 2);
    CHECK(frames == 33);
    CHECK(frames - 1 == 32);    // last frame's index, if it were counted as one
}

void check_size_guards()
{
    using namespace mobilinkd::m17;

    // Basic mode: at least one payload byte, at most 823.
    CHECK(packet_size_ok(1, 0));
    CHECK(!packet_size_ok(0, 0));
    CHECK(packet_size_ok(MAX_PACKET_DATA, 0));
    CHECK(!packet_size_ok(MAX_PACKET_DATA + 1, 0));

    // Full mode: the 30-byte LSF plus at least one payload byte, and at most
    // 823 payload bytes.  Exactly 30 bytes has no payload and is rejected.
    CHECK(!packet_size_ok(LSF_SIZE, LSF_SIZE));
    CHECK(packet_size_ok(LSF_SIZE + 1, LSF_SIZE));
    CHECK(packet_size_ok(LSF_SIZE + MAX_PACKET_DATA, LSF_SIZE));
    CHECK(!packet_size_ok(LSF_SIZE + MAX_PACKET_DATA + 1, LSF_SIZE));

    // 824 payload bytes is rejected: with the FCS it is one byte past 33 x 25.
    CHECK(!packet_size_ok(824, 0));
    CHECK(824 + 2 > MAX_PACKET_FRAMES * PACKET_CHUNK_SIZE);
}

void check_chunk_padding()
{
    using namespace mobilinkd::m17;

    std::array<uint8_t, PACKET_CHUNK_SIZE> src;
    for (size_t i = 0; i != src.size(); ++i) src[i] = uint8_t(0xA0 + i);

    // A short final chunk must be zero padded.  The destination is pre-dirtied
    // so that a missing fill shows up as stale bytes -- the exact defect the
    // framing fix addressed (the tail of the last chunk used to carry bytes from
    // the preceding chunk onto the air).
    std::array<uint8_t, PACKET_CHUNK_SIZE + 1> chunk;
    chunk.fill(0xAA);
    build_packet_chunk(chunk, src.begin(), src.begin() + 12, 12, 7, true);

    for (size_t i = 0; i != 12; ++i) CHECK(chunk[i] == src[i]);
    for (size_t i = 12; i != PACKET_CHUNK_SIZE; ++i) CHECK(chunk[i] == 0);
    CHECK(chunk[PACKET_CHUNK_SIZE] == packet_metadata(7, 12, true));

    // A full chunk copies every byte and pads nothing.
    chunk.fill(0xAA);
    build_packet_chunk(chunk, src.begin(), src.end(), PACKET_CHUNK_SIZE, 3, false);

    for (size_t i = 0; i != PACKET_CHUNK_SIZE; ++i) CHECK(chunk[i] == src[i]);
    CHECK(chunk[PACKET_CHUNK_SIZE] == packet_metadata(3, PACKET_CHUNK_SIZE, false));

    // The single-byte tail is the other extreme of the padding path.
    chunk.fill(0xAA);
    build_packet_chunk(chunk, src.begin(), src.begin() + 1, 1, 31, false);

    CHECK(chunk[0] == src[0]);
    for (size_t i = 1; i != PACKET_CHUNK_SIZE; ++i) CHECK(chunk[i] == 0);
}

} // namespace

int main()
{
    using namespace mobilinkd::m17;

    // Every admissible payload size, 1..823 bytes.
    for (size_t n = 1; n <= MAX_PACKET_DATA; ++n)
    {
        check_framing(n + 2);
    }

    check_max_size();
    check_size_guards();
    check_chunk_padding();

    if (failures != 0)
    {
        std::printf("%d check(s) failed\n", failures);
        return EXIT_FAILURE;
    }

    std::printf("M17 packet framing: all checks passed (1..%u payload bytes)\n",
        static_cast<unsigned>(MAX_PACKET_DATA));
    return EXIT_SUCCESS;
}
