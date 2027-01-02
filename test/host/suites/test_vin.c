/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "td_test.h"
#include "vin.h"

TEST(failed_contact_reports_how_to_retry) {
    TEST_ASSERT_EQUAL_STRING(
        "Check vehicle power, cable and ignition, then retry",
        vin_status_name(VIN_CONTACT));
}

TEST(gateway_reports_an_engine_miss_without_prompting_for_a_vin) {
    TEST_ASSERT_EQUAL_STRING("CAN gateway detected. No engine ECU identified.",
                             vin_status_name(VIN_GATEWAY));
}

TEST(valid_counted_vins_are_terminated) {
    static const char *const examples[] = {"1HGEJ6622TA000001",
                                           "1M8GDM9AXKP042788"};
    for (unsigned i = 0; i < 2; ++i) {
        vin_result_t out;
        memset(&out, 0xa5, sizeof(out));
        TEST_ASSERT_EQUAL_INT(
            VIN_OK, vin_decode((const uint8_t *)examples[i], 17, &out));
        TEST_ASSERT_EQUAL_STRING(examples[i], out.text);
    }
}

TEST(invalid_input_never_leaves_an_old_vin) {
    uint8_t text[] = "1HGEJ6622TA000001";
    vin_result_t out;
    for (unsigned i = 0; i < 17; ++i) {
        uint8_t saved = text[i];
        text[i] = 0;
        memset(&out, 0xa5, sizeof(out));
        TEST_ASSERT_EQUAL_INT(VIN_INVALID, vin_decode(text, 17, &out));
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
        text[i] = saved;
    }
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, vin_decode(NULL, 17, &out));
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, vin_decode(text, 22, &out));
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, vin_decode(text, 17, NULL));
}

TEST(classic_correction_cases_are_not_vin_successes) {
    uint8_t text[21];
    vin_result_t out;
    memset(text, 'A', sizeof(text));
    for (size_t length = 0; length <= 21; ++length) {
        TEST_ASSERT_EQUAL_INT(VIN_NEEDS_CORRECTION,
                              vin_decode(text, length, &out));
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
    memcpy(text, "1HGEJ6620TA000001", 17);
    TEST_ASSERT_EQUAL_INT(VIN_NEEDS_CORRECTION, vin_decode(text, 17, &out));
}

TEST(a_valid_digit_cannot_publish_printable_non_vin_characters) {
    /* Each text passes the legacy digit calculation. Its alphabet still
     * needs operator correction; it cannot be a successful electronic VIN. */
    static const char *const examples[] = {
        "1IGEJ6621TA000001", "1OGEJ662XTA000001", "1QGEJ6622TA000001",
        "1hGEJ6621TA000001", "1 GEJ6621TA000001", "1-GEJ6621TA000001"};
    for (unsigned i = 0; i < sizeof(examples) / sizeof(examples[0]); ++i) {
        vin_result_t out;
        memset(&out, 0xa5, sizeof(out));
        TEST_ASSERT_EQUAL_INT(
            VIN_NEEDS_CORRECTION,
            vin_decode((const uint8_t *)examples[i], 17, &out));
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
}
