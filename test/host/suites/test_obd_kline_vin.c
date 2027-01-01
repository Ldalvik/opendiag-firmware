/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "kline_codec.h"
#include "obd_kline_vin.h"
#include "td_test.h"

static const char good[] = "1HGEJ6622TA000001";

static size_t frame(uint8_t *out, bool kwp, bool long_header,
                    const uint8_t *pdu, size_t length) {
    out[0] = kwp ? (long_header ? 0x80 : 0x80 | length) : 0x48;
    out[1] = kwp ? 0xf1 : 0x6b;
    out[2] = 0x10;
    size_t n = 3;
    if (kwp && long_header)
        out[n++] = length;
    memcpy(out + n, pdu, length);
    n += length;
    out[n] = kline_checksum(out, n);
    return n + 1;
}

static size_t record(uint8_t *out, bool kwp, bool long_header, unsigned index) {
    uint8_t pdu[7] = {0x49, 2, index};
    if (index == 1)
        pdu[6] = good[0];
    else
        memcpy(pdu + 3, good + 1 + (index - 2) * 4, 4);
    return frame(out, kwp, long_header, pdu, sizeof(pdu));
}

TEST(iso_and_kwp_require_five_ordered_checksummed_records) {
    for (unsigned mode = 0; mode < 3; ++mode) {
        obd_kline_vin_t vin = {0};
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(VIN_ABSENT, obd_kline_vin_finish(&vin, &out));
        for (unsigned i = 1; i <= 5; ++i) {
            uint8_t bytes[25];
            size_t n = record(bytes, mode != 0, mode == 2, i);
            TEST_ASSERT_EQUAL_INT(
                VIN_OK, obd_kline_vin_feed(&vin, mode != 0, bytes, n));
            TEST_ASSERT_EQUAL_INT(i == 5, vin.complete);
            TEST_ASSERT_EQUAL_INT(i == 5 ? VIN_OK : VIN_INVALID,
                                  obd_kline_vin_finish(&vin, &out));
        }
        TEST_ASSERT_EQUAL_STRING(good, out.text);
    }
}

TEST(kwp_can_return_one_full_vin_with_short_or_long_header) {
    uint8_t pdu[20] = {0x49, 2, 1};
    memcpy(pdu + 3, good, 17);
    for (unsigned long_header = 0; long_header < 2; ++long_header) {
        uint8_t bytes[25];
        size_t n = frame(bytes, true, long_header, pdu, sizeof(pdu));
        obd_kline_vin_t vin = {0};
        TEST_ASSERT_EQUAL_INT(VIN_OK, obd_kline_vin_feed(&vin, true, bytes, n));
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(VIN_OK, obd_kline_vin_finish(&vin, &out));
        TEST_ASSERT_EQUAL_STRING(good, out.text);
        TEST_ASSERT_EQUAL_INT(VIN_CONFLICT,
                              obd_kline_vin_feed(&vin, true, bytes, n));
    }
}

TEST(record_headers_padding_source_pid_and_checksum_are_all_checked) {
    for (unsigned fault = 0; fault < 8; ++fault) {
        uint8_t bytes[25];
        size_t n = record(bytes, false, false, 1);
        if (fault == 0)
            bytes[0] = 0x49;
        if (fault == 1)
            bytes[1] = 0xf1;
        if (fault == 2)
            bytes[2] = 0x11;
        if (fault == 3)
            bytes[4] = 3;
        if (fault == 4)
            bytes[5] = 0;
        if (fault == 5)
            bytes[6] = 1;
        bytes[n - 1] = kline_checksum(bytes, n - 1);
        if (fault == 6)
            bytes[n - 1] ^= 1;
        if (fault == 7)
            --n;
        obd_kline_vin_t vin = {0};
        TEST_ASSERT_EQUAL_INT(fault == 2 ? VIN_CONFLICT : VIN_INVALID,
                              obd_kline_vin_feed(&vin, false, bytes, n));
    }
}

TEST(duplicate_and_out_of_order_records_cannot_supply_a_vin) {
    uint8_t bytes[25];
    obd_kline_vin_t vin = {0};
    size_t n = record(bytes, false, false, 2);
    TEST_ASSERT_EQUAL_INT(VIN_INVALID,
                          obd_kline_vin_feed(&vin, false, bytes, n));
    n = record(bytes, false, false, 1);
    TEST_ASSERT_EQUAL_INT(VIN_OK, obd_kline_vin_feed(&vin, false, bytes, n));
    TEST_ASSERT_EQUAL_INT(VIN_CONFLICT,
                          obd_kline_vin_feed(&vin, false, bytes, n));
    n = record(bytes, false, false, 3);
    TEST_ASSERT_EQUAL_INT(VIN_INVALID,
                          obd_kline_vin_feed(&vin, false, bytes, n));
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_kline_vin_finish(&vin, &out));
    TEST_ASSERT_EQUAL_INT(0, out.text[0]);
}

TEST(negative_replies_and_bad_vin_digits_never_publish) {
    uint8_t bytes[25], pdu[20] = {0x49, 2, 1};
    obd_kline_vin_t vin = {0};
    size_t n = frame(bytes, true, false, (uint8_t[]){0x7f, 9, 0x78}, 3);
    TEST_ASSERT_EQUAL_INT(VIN_UNAVAILABLE,
                          obd_kline_vin_feed(&vin, true, bytes, n));
    memcpy(pdu + 3, good, 17);
    pdu[11] = '0';
    n = frame(bytes, true, false, pdu, sizeof(pdu));
    TEST_ASSERT_EQUAL_INT(VIN_OK, obd_kline_vin_feed(&vin, true, bytes, n));
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_NEEDS_CORRECTION,
                          obd_kline_vin_finish(&vin, &out));
    TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    TEST_ASSERT_EQUAL_INT(VIN_INVALID,
                          obd_kline_vin_feed(NULL, true, bytes, n));
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_kline_vin_feed(&vin, true, NULL, n));
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_kline_vin_finish(NULL, &out));
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_kline_vin_finish(&vin, NULL));
}
