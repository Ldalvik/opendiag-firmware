/* SPDX-License-Identifier: GPL-3.0-only */
#include "obd_can.h"
#include "vin_can_harness.h"

#define RX29(a) (CAN_EFF_FLAG | 0x18daf100u | (a))
#define TX29(a) (CAN_EFF_FLAG | 0x18da00f1u | ((uint32_t)(a) << 8))

static unsigned query(uint32_t target) {
    return vc_write(target, (uint8_t[8]){3, 0x22, 0xf1, 0x90});
}

/* Expected wire order is independent of the production probe table. */
static unsigned probes(uint32_t rate, unsigned last) {
    const uint32_t fast[] = {0x7df,      CAN_EFF_FLAG | 0x18db33f1u,
                             0x7e0,      TX29(0x0e),
                             TX29(0x10), TX29(0x11)};
    const uint32_t slow[] = {0x7df, CAN_EFF_FLAG | 0x18db33f1u, 0x7e0,
                             TX29(0x10)};
    TEST_ASSERT(last < (rate == 500000 ? 6 : 4));
    for (unsigned i = 0; i <= last; ++i)
        query(rate == 500000 ? fast[i] : slow[i]);
    return vc.expected_count;
}

static unsigned control(uint32_t source) {
    return vc_write(source <= 0x7ff ? source - 8 : TX29(source & 255),
                    (uint8_t[8]){0x30});
}

static unsigned record(unsigned tx, uint32_t source, const uint8_t *data,
                       size_t length) {
    unsigned first = vc.count;
    uint8_t frame[8] = {0x10, (uint8_t)length};
    memcpy(frame + 2, data, 6);
    vc_event(1, tx, source, frame);
    unsigned fc = control(source);
    for (size_t offset = 6, sequence = 1; offset < length;
         offset += 7, ++sequence) {
        memset(frame, 0xa5, sizeof(frame)); /* CAN padding is not PDU data. */
        frame[0] = 0x20 | sequence;
        size_t n = length - offset < 7 ? length - offset : 7;
        memcpy(frame + 1, data + offset, n);
        vc_event(1, fc, source, frame);
    }
    return first;
}

static unsigned vin_reply(unsigned tx, uint32_t source, const char *vin,
                          bool counted, size_t length) {
    uint8_t data[32] = {0x62, 0xf1, 0x90};
    if (counted)
        data[3] = 17;
    memcpy(data + (counted ? 4 : 3), vin, 17);
    if (counted)
        memset(data + 21, 0x5a, sizeof(data) - 21);
    return record(tx, source, data, length);
}

static void run(vin_status_t expected, uint32_t rate) {
    vin_can_observation_t seen = vc_seen(rate);
    vin_result_t out;
    memset(&out, 0xa5, sizeof(out));
    TEST_ASSERT_EQUAL_INT(expected, uds_can_read(&seen, &out));
    if (expected == VIN_OK) {
        TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
        TEST_ASSERT_EQUAL_INT(vc.count, vc.next);
    } else
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    if (expected == VIN_OK || expected == VIN_ABSENT)
        TEST_ASSERT_EQUAL_INT(vc.expected_count, vc.sends);
}

TEST(uds_functional_and_bounded_physical_probes_use_only_the_observed_rate) {
    for (unsigned slow = 0; slow < 2; ++slow) {
        uint32_t rate = slow ? 250000 : 500000;
        for (unsigned step = 0; step < (slow ? 4u : 6u); ++step) {
            td_setup();
            unsigned tx = probes(rate, step);
            uint32_t target = vc.expected[tx - 1].id;
            uint32_t source = step == 0         ? 0x7e9
                              : step == 1       ? RX29(0x10)
                              : target <= 0x7ff ? target + 8
                                                : RX29((target >> 8) & 255);
            vin_reply(tx, source, "1HGEJ6622TA000001", false, 20);
            run(VIN_OK, rate);
            TEST_ASSERT_EQUAL_INT(rate, vc.config[0].bitrate);
            TEST_ASSERT_EQUAL_INT(1, vc.opens);
            TEST_ASSERT_EQUAL_INT(1, vc.closes);
            TEST_ASSERT_FALSE(vc.held);
        }
    }
}

TEST(only_all_clean_misses_return_absent_after_the_complete_probe_list) {
    for (unsigned slow = 0; slow < 2; ++slow) {
        td_setup();
        uint32_t rate = slow ? 250000 : 500000;
        probes(rate, slow ? 3 : 5);
        run(VIN_ABSENT, rate);
        TEST_ASSERT_EQUAL_INT(slow ? 4 : 6, vc.sends);
    }
}

TEST(mode09_closes_before_uds_reopens_using_the_same_scan_observation) {
    vc_write(0x7df, (uint8_t[8]){2, 9, 2});
    vc_write(CAN_EFF_FLAG | 0x18db33f1u, (uint8_t[8]){2, 9, 2});
    vin_reply(query(0x7df), 0x7e8, "1HGEJ6622TA000001", false, 20);
    for (unsigned i = 0; i < vc.count; ++i)
        vc.events[i].opened = 2;
    vin_can_observation_t seen = vc_seen(500000);
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_ABSENT, obd_can_read(&seen, &out));
    TEST_ASSERT_FALSE(vc.held);
    TEST_ASSERT_EQUAL_INT(1, vc.closes);
    TEST_ASSERT_EQUAL_INT(2, vc.sends);
    TEST_ASSERT_EQUAL_INT(VIN_OK, uds_can_read(&seen, &out));
    TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
    TEST_ASSERT_EQUAL_INT(2, vc.opens);
    TEST_ASSERT_EQUAL_INT(2, vc.closes);
    TEST_ASSERT_EQUAL_INT(vc.expected_count, vc.sends);
    TEST_ASSERT_EQUAL_INT(vc.count, vc.next);
    TEST_ASSERT_EQUAL_INT(vc.config[0].bitrate, vc.config[1].bitrate);
    TEST_ASSERT_FALSE(vc.held);
}

TEST(uds_only_unsupported_negatives_allow_the_next_probe) {
    const unsigned codes[] = {0x11, 0x12, 0x31, 0, 0x21, 0x22, 0x33};
    for (size_t i = 0; i < sizeof(codes) / sizeof(codes[0]); ++i) {
        td_setup();
        unsigned tx = query(0x7df);
        vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 0x22, codes[i]});
        if (i < 3)
            vin_reply(query(CAN_EFF_FLAG | 0x18db33f1u), RX29(0x10),
                      "1HGEJ6622TA000001", false, 20);
        run(i < 3 ? VIN_OK : VIN_UNAVAILABLE, 500000);
        if (i >= 3)
            TEST_ASSERT_EQUAL_INT(1, vc.sends);
    }
}

TEST(uds_decodes_plain_counted_and_zero_padded_records_after_full_reassembly) {
    const unsigned sizes[] = {20, 22, 27, 21, 22, 23, 24};
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); ++i) {
        td_setup();
        vin_reply(query(0x7df), 0x7e8, "1HGEJ6622TA000001", i >= 3, sizes[i]);
        run(VIN_OK, 500000);
    }
}

TEST(uds_rejects_wrong_did_length_and_count_before_flow_control) {
    for (unsigned fault = 0; fault < 5; ++fault) {
        td_setup();
        uint8_t data[28] = {0x62, 0xf1, 0x90};
        memcpy(data + 3, "1HGEJ6622TA000001", 17);
        size_t length = 20;
        if (fault == 0)
            data[2] = 0x91;
        if (fault == 1)
            length = 19;
        if (fault == 2)
            length = 28;
        if (fault == 3) {
            data[3] = 17;
            length = 25;
        }
        if (fault == 4) {
            data[3] = 0xff;
            length = 21;
        }
        record(query(0x7df), 0x7e8, data, length);
        run(VIN_INVALID, 500000);
        TEST_ASSERT_EQUAL_INT(1, vc.sends);
    }
}

TEST(nonzero_uncounted_suffix_and_bad_vin_never_fall_through_to_another_probe) {
    for (unsigned fault = 0; fault < 3; ++fault) {
        td_setup();
        uint8_t data[27] = {0x62, 0xf1, 0x90};
        memcpy(data + 3, "1HGEJ6622TA000001", 17);
        if (fault == 0)
            data[26] = 1;
        if (fault == 1)
            data[11] = '0';
        if (fault == 2)
            data[4] = 'O';
        record(query(0x7df), 0x7e8, data, sizeof(data));
        run(fault ? VIN_NEEDS_CORRECTION : VIN_INVALID, 500000);
        TEST_ASSERT_EQUAL_INT(2, vc.sends);
    }
}

TEST(functional_vins_must_all_be_complete_valid_and_equal) {
    for (unsigned fault = 0; fault < 4; ++fault) {
        td_setup();
        unsigned tx = query(0x7df);
        vin_reply(tx, 0x7e8, "1HGEJ6622TA000001", false, 20);
        unsigned first = vin_reply(tx, 0x7e9,
                                   fault == 1   ? "1M8GDM9AXKP042788"
                                   : fault == 2 ? "1HGEJ6620TA000001"
                                                : "1HGEJ6622TA000001",
                                   true, 24);
        if (fault == 3)
            vc.count = first + 1; /* Second ECU starts but never finishes. */
        run(fault == 0   ? VIN_OK
            : fault == 1 ? VIN_CONFLICT
            : fault == 2 ? VIN_NEEDS_CORRECTION
                         : VIN_INVALID,
            500000);
    }
}

TEST(uds_interleaved_sources_keep_independent_fc_confirmation_and_reassembly) {
    unsigned tx = query(0x7df);
    uint8_t data[20] = {0x62, 0xf1, 0x90};
    memcpy(data + 3, "1HGEJ6622TA000001", 17);
    uint8_t frame[8] = {0x10, 20};
    memcpy(frame + 2, data, 6);
    vc_event(1, tx, 0x7e8, frame);
    unsigned first_fc = control(0x7e8);
    vc_event(1, first_fc, 0x7e9, frame)->stale = true;
    unsigned second_fc = control(0x7e9);
    for (unsigned i = 0; i < 2; ++i) {
        frame[0] = 0x21 + i;
        memcpy(frame + 1, data + 6 + 7 * i, 7);
        vc_event(1, second_fc, 0x7e8, frame);
        vc_event(1, second_fc, 0x7e9, frame);
    }
    run(VIN_OK, 500000);
}

TEST(uds_accepts_eight_responders_but_never_silently_drops_a_ninth) {
    unsigned tx = query(0x7df);
    for (unsigned i = 0; i < 8; ++i)
        vin_reply(tx, 0x7e8 + i, "1HGEJ6622TA000001", false, 20);
    run(VIN_OK, 500000);
    td_setup();
    query(0x7df);
    tx = query(CAN_EFF_FLAG | 0x18db33f1u);
    for (unsigned i = 0; i < 9; ++i)
        vc_event(1, tx, RX29(0x10 + i), (uint8_t[8]){3, 0x7f, 0x22, 0x31});
    run(VIN_CONFLICT, 500000);
}

TEST(physical_probes_reject_other_ecus_and_wrong_address_widths) {
    for (unsigned extended = 0; extended < 2; ++extended) {
        td_setup();
        unsigned tx = probes(500000, extended ? 3 : 2);
        vin_reply(tx, extended ? RX29(0x10) : 0x7e9, "1HGEJ6622TA000001", false,
                  20);
        run(VIN_CONFLICT, 500000);
        TEST_ASSERT_EQUAL_INT(tx, vc.sends);
    }
    td_setup();
    vin_reply(query(0x7df), RX29(0x10), "1HGEJ6622TA000001", false, 20);
    run(VIN_CONFLICT, 500000);
}

TEST(pending_uds_can_finish_but_repeated_pending_never_renews_the_cap) {
    unsigned tx = query(0x7df);
    vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 0x22, 0x78});
    unsigned first = vin_reply(tx, 0x7e8, "1HGEJ6622TA000001", true, 24);
    vc.events[first].delay = 4800;
    run(VIN_OK, 500000);
    for (unsigned repeated = 0; repeated < 2; ++repeated) {
        td_setup();
        tx = query(0x7df);
        vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 0x22, 0x78});
        if (repeated)
            for (unsigned i = 0; i < 6; ++i)
                vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 0x22, 0x78})
                    ->delay = 900;
        run(VIN_TIMEOUT, 500000);
        int64_t elapsed = esp_timer_get_time() - vc.tx_end;
        TEST_ASSERT(elapsed >= 5000000 && elapsed < 5020000);
        TEST_ASSERT_EQUAL_INT(1, vc.sends);
    }
}

TEST(pending_cannot_admit_new_ecus_or_extend_another_ecus_interframe_timer) {
    unsigned tx = query(0x7df);
    vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 0x22, 0x78});
    vc_event(1, tx, 0x7e9, (uint8_t[8]){3, 0x7f, 0x22, 0x31})->delay = 600;
    run(VIN_CONFLICT, 500000);
    td_setup();
    tx = query(0x7df);
    vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 0x22, 0x78});
    unsigned first = vin_reply(tx, 0x7e9, "1HGEJ6622TA000001", false, 20);
    vc.events[first + 1].delay = 1001;
    run(VIN_INVALID, 500000);
}

TEST(uds_rejects_sequence_loss_stale_frames_and_wrong_service_negatives) {
    for (unsigned fault = 0; fault < 6; ++fault) {
        td_setup();
        unsigned tx = query(0x7df);
        unsigned first = vin_reply(tx, 0x7e8, "1HGEJ6622TA000001", false, 20);
        if (fault == 0)
            vc.events[first + 1].frame.data[0] = 0x22;
        if (fault == 1)
            vc.events[first].lost = true;
        if (fault == 2)
            vc.events[first].status = BUS_RX_BUFFER_OVERFLOW;
        if (fault == 3)
            vc.events[first + 1].stale = true;
        if (fault == 4)
            vc.events[first].future = true;
        if (fault == 5)
            memcpy(vc.events[first].frame.data, "\x03\x7f\x09\x31", 4);
        run(fault == 1 || fault == 2   ? VIN_IO_ERROR
            : fault == 3 || fault == 4 ? VIN_CONFLICT
                                       : VIN_INVALID,
            500000);
    }
}

TEST(uds_missing_ack_cancellation_and_failed_cleanup_never_publish) {
    for (unsigned fault = 0; fault < 6; ++fault) {
        td_setup();
        vin_reply(query(0x7df), 0x7e8, "1HGEJ6622TA000001", false, 20);
        if (fault == 0)
            vc.fail_tx = 1;
        if (fault == 1)
            vc.stall_tx = 1;
        if (fault == 2)
            vc.cancel_at = 100;
        if (fault == 3)
            vc.abort_at = 100;
        if (fault == 4)
            vc.fail_close = 1;
        if (fault == 5)
            vc.lose_close = 1;
        run(fault == 2 || fault == 3 || fault == 5 ? VIN_CANCELLED
                                                   : VIN_IO_ERROR,
            500000);
        TEST_ASSERT_EQUAL_INT(fault == 4, vc.held);
    }
}

TEST(uds_obeys_claims_invalid_observations_and_the_original_scan_deadline) {
    for (unsigned fault = 0; fault < 6; ++fault) {
        td_setup();
        vin_can_observation_t seen = vc_seen(500000);
        if (fault == 0)
            vc.held = true;
        if (fault == 1)
            vc.aux = true;
        if (fault == 2)
            seen.bitrate = 125000;
        if (fault == 3)
            seen.deadline = 0;
        if (fault == 4)
            vc.live = false;
        if (fault == 5) {
            seen.deadline = esp_timer_get_time() + 100000;
            query(0x7df);
        }
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(fault < 2    ? VIN_BUSY
                              : fault == 2 ? VIN_INVALID
                              : fault == 4 ? VIN_CANCELLED
                                           : VIN_TIMEOUT,
                              uds_can_read(&seen, &out));
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
        TEST_ASSERT_EQUAL_INT(fault == 5, vc.sends);
        TEST_ASSERT_EQUAL_INT(fault == 0, vc.held);
    }
}

TEST(uds_reassembly_tolerates_the_driver_timestamp_rollover) {
    fake_clock_advance_ms(UINT32_MAX / 1000 - 3);
    vin_reply(query(0x7df), 0x7e8, "1HGEJ6622TA000001", false, 27);
    run(VIN_OK, 500000);
}
