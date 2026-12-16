// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

/*
 * Format the host-facing serial number string from the 6-byte STM32UID
 * hash and the programmed mobilinkd serial number.  Unprogrammed OTP reads
 * as 0xFFFFFFFF; report NONE instead of printing 4294967295.
 */
static inline void format_serial_number(char* out, size_t size,
    const uint8_t serial[6], uint32_t serial_number)
{
    if (serial_number == 0xFFFFFFFFu) {
        snprintf(out, size, "%02X%02X%02X%02X%02X%02X (NONE)",
            serial[0], serial[1], serial[2],
            serial[3], serial[4], serial[5]);
    } else {
        snprintf(out, size, "%02X%02X%02X%02X%02X%02X (%04lu)",
            serial[0], serial[1], serial[2],
            serial[3], serial[4], serial[5],
            (unsigned long) serial_number);
    }
}

/*
 * Build a direct GET_SERIAL_NUMBER hardware reply: the hardware command byte
 * followed by the exact serial number string, with no trailing NUL padding.
 */
static inline uint16_t format_serial_number_reply(uint8_t* out, size_t capacity,
    uint8_t command, const char* serial_number)
{
    if (capacity < 2) return 0;

    size_t len = 0;
    while (serial_number[len] != '\0' && len + 2 <= capacity) {
        out[len + 1] = (uint8_t) serial_number[len];
        ++len;
    }
    out[0] = command;
    return (uint16_t) (len + 1);
}
