// Copyright 2020 Rob Riggs <rob@mobilinkd.com>
// All rights reserved.

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstddef>

namespace mobilinkd { namespace m17 {

constexpr size_t FILTER_TAP_NUM = 80;
constexpr size_t FILTER_TAP_NUM_9 = 90;
constexpr size_t FILTER_TAP_NUM_11 = 110;
constexpr size_t FILTER_TAP_NUM_15 = 150;
constexpr size_t FILTER_TAP_NUM_21 = 210;

// Link Setup Frame: 28 bytes of LSD (DST, SRC, TYPE, META) plus a 2-byte CRC.
constexpr size_t LSF_SIZE = 30;

// Packet Mode.  Data is carried in 25-byte chunks; the last chunk is zero padded
// and its metadata byte holds the EOF flag plus the count of valid bytes.
// Spec 2.9: 1 to 33 packet frames, up to 823 bytes of application data.
constexpr size_t PACKET_CHUNK_SIZE = 25;
constexpr size_t MAX_PACKET_DATA = 823;
constexpr size_t MAX_PACKET_FRAMES = 33;

// Packet metadata byte: bit 7 is EOF, bits 6..2 are the frame index (EOF = 0)
// or the number of valid bytes in the frame (EOF = 1).  Bits 1 and 0 are zero.
constexpr uint8_t PACKET_EOF = 0x80;

// True when `frame_size` bytes (the payload after any LSF, before the 2-byte
// FCS is added) fit in at most MAX_PACKET_FRAMES packet frames.  `lsf_size` is
// 0 for basic mode and LSF_SIZE for full mode; full mode therefore needs at
// least one payload byte after the LSF.  823 payload bytes + 2 FCS is exactly
// 33 x 25, so every admissible packet ends on or before index 32 and a
// non-final frame never carries index 32 (which would read as EOF).
inline constexpr bool packet_size_ok(size_t frame_size, size_t lsf_size)
{
    return frame_size > lsf_size
        && frame_size - lsf_size <= MAX_PACKET_DATA;
}

inline constexpr size_t packet_frame_count(size_t data_size)
{
    return (data_size + PACKET_CHUNK_SIZE - 1) / PACKET_CHUNK_SIZE;
}

inline constexpr uint8_t packet_metadata(uint8_t frame_number, size_t len, bool last)
{
    return last ? uint8_t(PACKET_EOF | (len << 2)) : uint8_t(frame_number << 2);
}

// Build one 25-byte packet frame plus its metadata byte.  A short final chunk is
// zero padded (spec 2.9.1); without the fill the tail carries whatever the
// previous chunk left in the scratch array, which is the defect the framing fix
// addressed.  Shared with the host test so that fill cannot be removed without
// the test noticing.
template <typename IT>
inline void build_packet_chunk(std::array<uint8_t, PACKET_CHUNK_SIZE + 1>& out,
    IT first, IT end, size_t len, uint8_t frame_number, bool is_last)
{
    out.fill(0);
    std::copy(first, end, out.begin());
    out[PACKET_CHUNK_SIZE] = packet_metadata(frame_number, len, is_last);
}


extern const std::array<int16_t, FILTER_TAP_NUM> rrc_taps;
extern const std::array<int16_t, FILTER_TAP_NUM_9> rrc_taps_9;
extern const std::array<int16_t, FILTER_TAP_NUM_11> rrc_taps_11;
extern const std::array<int16_t, FILTER_TAP_NUM_15> rrc_taps_15;
extern const std::array<int16_t, FILTER_TAP_NUM_21> rrc_taps_21;

extern const std::array<float, FILTER_TAP_NUM> rrc_taps_f;
extern const std::array<float, FILTER_TAP_NUM_9> rrc_taps_f9;
extern const std::array<float, FILTER_TAP_NUM_11> rrc_taps_f11;
extern const std::array<float, FILTER_TAP_NUM_15> rrc_taps_f15;

constexpr std::array<uint8_t, 2> LSF_SYNC = { 0x55, 0xF7 };
constexpr std::array<uint8_t, 2> STREAM_SYNC = { 0xFF, 0x5D };
constexpr std::array<uint8_t, 2> PACKET_SYNC = { 0x75, 0xFF };
constexpr std::array<uint8_t, 2> BERT_SYNC = { 0xDF, 0x55 };
constexpr std::array<uint8_t, 2> EOT_SYNC = { 0x55, 0x5D };

inline constexpr uint16_t sync_word(std::array<uint8_t, 2> sw)
{
    return sw[0] * 256 + sw[1];
}

}} // mobilinkd::m17
