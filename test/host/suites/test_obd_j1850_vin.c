/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "j1850_common.h"
#include "obd_j1850_vin.h"
#include "td_test.h"

static vin_status_t feed(obd_j1850_vin_t *s, uint8_t address, unsigned index,
                         const char *padded) {
    uint8_t frame[11] = {0x41, 0x6b, address, 0x49, 2, index};
    memcpy(frame + 6, padded + 4 * (index - 1), 4);
    frame[10] = j1850_crc(frame, 10);
    return obd_j1850_vin_feed(s, true, frame, sizeof(frame));
}

static const char good[] = "\0\0\0"
                           "1HGEJ6622TA000001";

TEST(all_eight_sources_can_complete_interleaved_records) {
    obd_j1850_vin_t s = {0};
    vin_result_t out;
    TEST_ASSERT(sizeof(s.sources) <= 160);
    TEST_ASSERT_EQUAL_INT(VIN_ABSENT, obd_j1850_vin_finish(&s, &out));
    for (unsigned index = 1; index <= 5; ++index) {
        for (unsigned ecu = 0; ecu < 8; ++ecu)
            TEST_ASSERT_EQUAL_INT(VIN_OK, feed(&s, 0x10 + ecu, index, good));
        TEST_ASSERT_EQUAL_INT(index == 5 ? VIN_OK : VIN_INVALID,
                              obd_j1850_vin_finish(&s, &out));
    }
    TEST_ASSERT_EQUAL_STRING(good + 3, out.text);
    TEST_ASSERT_EQUAL_INT(VIN_CONFLICT, feed(&s, 0x17, 5, good));
    TEST_ASSERT_EQUAL_INT(VIN_CONFLICT, feed(&s, 0x18, 1, good));
}

TEST(first_failing_responder_determines_the_error_without_publishing) {
    const char bad_digit[] = "\0\0\0"
                             "1HGEJ6620TA000001";
    const char different[] = "\0\0\0"
                             "1M8GDM9AXKP042788";
    for (unsigned bad_first = 0; bad_first < 2; ++bad_first) {
        obd_j1850_vin_t s = {0};
        for (unsigned i = 1; i <= 5; ++i) {
            TEST_ASSERT_EQUAL_INT(VIN_OK, feed(&s, 0x10, i, good));
            TEST_ASSERT_EQUAL_INT(
                VIN_OK, feed(&s, 0x18, i, bad_first ? bad_digit : different));
            TEST_ASSERT_EQUAL_INT(
                VIN_OK, feed(&s, 0x11, i, bad_first ? different : bad_digit));
        }
        vin_result_t out = {.text = "old"};
        TEST_ASSERT_EQUAL_INT(bad_first ? VIN_NEEDS_CORRECTION : VIN_CONFLICT,
                              obd_j1850_vin_finish(&s, &out));
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
}
