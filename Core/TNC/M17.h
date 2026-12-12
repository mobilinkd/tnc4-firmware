// Copyright 2020 Rob Riggs <rob@mobilinkd.com>
// All rights reserved.

#pragma once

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

inline constexpr size_t packet_frame_count(size_t data_size)
{
    return (data_size + PACKET_CHUNK_SIZE - 1) / PACKET_CHUNK_SIZE;
}

inline constexpr uint8_t packet_metadata(uint8_t frame_number, size_t len, bool last)
{
    return last ? uint8_t(PACKET_EOF | (len << 2)) : uint8_t(frame_number << 2);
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
