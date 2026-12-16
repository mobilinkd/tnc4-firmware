// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.
//
// Host-side unit tests for the serial number string formatter (issue #7).

#include "serial_number.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

int failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
            ++failures;                                                      \
        }                                                                    \
    } while (0)

void test_programmed_serial()
{
    const uint8_t uid[6] = {0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6};
    char out[24];

    format_serial_number(out, sizeof(out), uid, 42);
    CHECK(std::strcmp(out, "A1B2C3D4E5F6 (0042)") == 0);

    format_serial_number(out, sizeof(out), uid, 123456);
    CHECK(std::strcmp(out, "A1B2C3D4E5F6 (123456)") == 0);
}

void test_unprogrammed_otp_reports_none()
{
    const uint8_t uid[6] = {0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6};
    char out[24];

    format_serial_number(out, sizeof(out), uid, 0xFFFFFFFFu);
    CHECK(std::strcmp(out, "A1B2C3D4E5F6 (NONE)") == 0);
}

void test_direct_reply_has_no_trailing_nuls()
{
    const uint8_t uid[6] = {0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6};
    char serial[24];
    uint8_t reply[24];

    format_serial_number(serial, sizeof(serial), uid, 0xFFFFFFFFu);
    const uint16_t len = format_serial_number_reply(reply, sizeof(reply),
        /* GET_SERIAL_NUMBER = */ 47, serial);
    const char* expected = "A1B2C3D4E5F6 (NONE)";
    const size_t expected_len = 1 + std::strlen(expected);

    CHECK(len == expected_len);
    CHECK(len < sizeof(reply));
    CHECK(reply[0] == 47);
    if (len == expected_len) {
        CHECK(std::memcmp(reply + 1, expected, expected_len - 1) == 0);
        CHECK(reply[len - 1] == ')');
    }

    format_serial_number(serial, sizeof(serial), uid, 42);
    const uint16_t programmed_len = format_serial_number_reply(reply,
        sizeof(reply), 47, serial);
    const char* programmed = "A1B2C3D4E5F6 (0042)";
    CHECK(programmed_len == 1 + std::strlen(programmed));
    CHECK(programmed_len < sizeof(reply));
    CHECK(std::memcmp(reply + 1, programmed,
        std::strlen(programmed)) == 0);
}

} // namespace

int main()
{
    test_programmed_serial();
    test_unprogrammed_otp_reports_none();
    test_direct_reply_has_no_trailing_nuls();

    if (failures != 0) {
        std::printf("%d failure(s)\n", failures);
        return EXIT_FAILURE;
    }
    std::printf("all serial number tests passed\n");
    return EXIT_SUCCESS;
}
