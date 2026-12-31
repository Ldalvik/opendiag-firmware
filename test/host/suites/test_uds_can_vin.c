/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "td_test.h"
#include "uds_can_vin.h"

static void check(const uint8_t *data, size_t length, vin_status_t expected) {
    vin_result_t out;
    memset(&out, 0xa5, sizeof(out));
    TEST_ASSERT_EQUAL_INT(expected, uds_can_vin_decode(data, length, &out));
    if (expected == VIN_OK)
        TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
    else
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
}

TEST(uds_plain_vin_and_only_documented_zero_padded_storage_are_accepted) {
    uint8_t data[28] = {0x62, 0xf1, 0x90};
    memcpy(data + 3, "1HGEJ6622TA000001", 17);
    for (size_t length = 0; length <= sizeof(data); ++length)
        check(data, length,
              length == 20 || length == 22 || length == 27 ? VIN_OK
                                                           : VIN_INVALID);
    /* Every application suffix byte is checked; CAN padding is separate. */
    for (size_t i = 20; i < 27; ++i) {
        data[i] = 0xff;
        check(data, 27, VIN_INVALID);
        data[i] = 0;
    }
}

TEST(uds_honda_count_must_be_17_with_only_bounded_unused_slots) {
    uint8_t data[28] = {0x62, 0xf1, 0x90, 17};
    memcpy(data + 4, "1HGEJ6622TA000001", 17);
    memset(data + 21, 0xa5, sizeof(data) - 21);
    for (size_t length = 0; length <= sizeof(data); ++length)
        check(data, length,
              length >= 21 && length <= 24 ? VIN_OK : VIN_INVALID);
    const unsigned bad[] = {0, 1, 16, 18, 20, 0xff};
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        data[3] = bad[i];
        check(data, 21, VIN_INVALID);
    }
}

TEST(uds_prefix_did_alphabet_and_check_digit_must_all_match) {
    uint8_t data[20] = {0x62, 0xf1, 0x90};
    memcpy(data + 3, "1HGEJ6622TA000001", 17);
    for (unsigned i = 0; i < 3; ++i) {
        data[i] ^= 1;
        TEST_ASSERT_FALSE(uds_can_vin_shape(data, sizeof(data)));
        check(data, sizeof(data), VIN_INVALID);
        data[i] ^= 1;
    }
    data[11] = '0';
    check(data, sizeof(data), VIN_NEEDS_CORRECTION);
    data[11] = '2';
    data[4] = 'O';
    check(data, sizeof(data), VIN_NEEDS_CORRECTION);
    data[4] = 0;
    check(data, sizeof(data), VIN_INVALID);
    check(NULL, 20, VIN_INVALID);
    TEST_ASSERT_FALSE(uds_can_vin_shape(NULL, 20));
    TEST_ASSERT_EQUAL_INT(VIN_INVALID,
                          uds_can_vin_decode(data, sizeof(data), NULL));
}
