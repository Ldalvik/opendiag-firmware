/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "obd_can_vin.h"
#include "td_test.h"

TEST(mode09_requires_one_complete_vin_record_and_preserves_validation) {
    uint8_t data[21] = {0x49, 2, 1};
    memcpy(data + 3, "1HGEJ6622TA000001", 17);
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_OK, obd_can_vin_decode(data, 20, &out));
    TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
    for (size_t length = 0; length <= 21; ++length) {
        if (length == 20)
            continue;
        TEST_ASSERT_EQUAL_INT(VIN_INVALID,
                              obd_can_vin_decode(data, length, &out));
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
    for (unsigned i = 0; i < 3; ++i) {
        data[i] ^= 1;
        TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_can_vin_decode(data, 20, &out));
        data[i] ^= 1;
    }
    data[11] = '0';
    TEST_ASSERT_EQUAL_INT(VIN_NEEDS_CORRECTION,
                          obd_can_vin_decode(data, 20, &out));
    TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    data[11] = '2';
    data[3] = 0;
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_can_vin_decode(data, 20, &out));
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_can_vin_decode(NULL, 20, &out));
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_can_vin_decode(data, 20, NULL));
}
