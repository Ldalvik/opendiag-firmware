/* SPDX-License-Identifier: GPL-3.0-only */
#include "obd_can.h"
#include "vin_can_harness.h"

#define RX29(a) (CAN_EFF_FLAG | 0x18daf100u | (a))
#define TX29(a) (CAN_EFF_FLAG | 0x18da00f1u | ((uint32_t)(a) << 8))

static unsigned request(bool extended) {
    return vc_write(extended ? CAN_EFF_FLAG | 0x18db33f1u : 0x7df,
                    (uint8_t[8]){2, 9, 2});
}
static unsigned fc(uint32_t source) {
    uint32_t target = source <= 0x7ff ? source - 8 : TX29(source & 255);
    return vc_write(target, (uint8_t[8]){0x30});
}
static void payload(uint8_t data[20], const char *vin) {
    memcpy(data, "\x49\x02\x01", 3);
    memcpy(data + 3, vin, 17);
}
static unsigned vin_reply(unsigned tx, uint32_t source, const char *vin) {
    uint8_t data[20];
    payload(data, vin);
    uint8_t first[8] = {0x10, 20};
    memcpy(first + 2, data, 6);
    unsigned index = vc.count;
    vc_event(1, tx, source, first);
    unsigned control = fc(source);
    for (unsigned i = 0; i < 2; ++i) {
        uint8_t frame[8] = {0x21 + i};
        memcpy(frame + 1, data + 6 + 7 * i, 7);
        vc_event(1, control, source, frame);
    }
    return index;
}
static void run(vin_status_t expected, uint32_t rate) {
    vin_can_observation_t seen = vc_seen(rate);
    vin_result_t out;
    memset(&out, 0xa5, sizeof(out));
    TEST_ASSERT_EQUAL_INT(expected, obd_can_read(&seen, &out));
    if (expected == VIN_OK) {
        TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
        TEST_ASSERT_EQUAL_INT(vc.count, vc.next);
    } else
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    if (expected == VIN_OK || expected == VIN_ABSENT)
        TEST_ASSERT_EQUAL_INT(vc.expected_count, vc.sends);
}

TEST(mode09_uses_both_can_rates_and_the_matching_physical_flow_control) {
    for (unsigned extended = 0; extended < 2; ++extended) {
        for (unsigned slow = 0; slow < 2; ++slow) {
            td_setup();
            request(false);
            if (extended)
                request(true);
            vin_reply(vc.expected_count, extended ? RX29(0x10) : 0x7e8,
                      "1HGEJ6622TA000001");
            run(VIN_OK, slow ? 250000 : 500000);
            TEST_ASSERT_EQUAL_INT(slow ? 250000 : 500000, vc.config[0].bitrate);
            TEST_ASSERT_EQUAL_INT(1, vc.opens);
            TEST_ASSERT_EQUAL_INT(1, vc.closes);
            TEST_ASSERT_FALSE(vc.held);
        }
    }
}
TEST(a_clean_empty_exchange_tries_each_width_once_then_returns_absent) {
    request(false);
    request(true);
    run(VIN_ABSENT, 500000);
    TEST_ASSERT(fake_clock_ms() >= 1000);
    TEST_ASSERT_EQUAL_INT(2, vc.sends);
}
TEST(only_unsupported_negatives_allow_the_next_address_width) {
    const unsigned codes[] = {0x11, 0x12, 0x31, 0x21, 0x22, 0x33, 0};
    for (unsigned i = 0; i < sizeof(codes) / sizeof(codes[0]); ++i) {
        td_setup();
        unsigned tx = request(false);
        vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 9, codes[i]});
        if (i < 3) {
            tx = request(true);
            vin_reply(tx, RX29(0x10), "1HGEJ6622TA000001");
        }
        run(i < 3 ? VIN_OK : VIN_UNAVAILABLE, 500000);
        if (i >= 3)
            TEST_ASSERT_EQUAL_INT(1, vc.sends);
    }
}
TEST(up_to_eight_independent_complete_responders_must_agree) {
    unsigned tx = request(false);
    for (unsigned i = 0; i < 8; ++i)
        vin_reply(tx, 0x7e8 + i, "1HGEJ6622TA000001");
    run(VIN_OK, 500000);
    TEST_ASSERT_EQUAL_INT(9, vc.sends);
    td_setup();
    tx = request(false);
    vin_reply(tx, 0x7e8, "1HGEJ6622TA000001");
    vin_reply(tx, 0x7e9, "1M8GDM9AXKP042788");
    run(VIN_CONFLICT, 500000);
}
TEST(a_ninth_source_is_never_merged_or_silently_dropped) {
    request(false);
    unsigned tx = request(true);
    for (unsigned i = 0; i < 9; ++i)
        vc_event(1, tx, RX29(0x10 + i), (uint8_t[8]){3, 0x7f, 9, 0x31});
    run(VIN_CONFLICT, 500000);
    TEST_ASSERT_EQUAL_INT(2, vc.sends);
}
TEST(interleaved_ecus_keep_their_own_receive_state_and_tx_confirmation) {
    unsigned tx = request(false);
    uint8_t data[20];
    payload(data, "1HGEJ6622TA000001");
    uint8_t first[8] = {0x10, 20};
    memcpy(first + 2, data, 6);
    vc_event(1, tx, 0x7e8, first);
    unsigned first_fc = fc(0x7e8);
    vc_event(1, first_fc, 0x7e9, first)->stale = true;
    unsigned second_fc = fc(0x7e9);
    for (unsigned i = 0; i < 2; ++i) {
        uint8_t frame[8] = {0x21 + i};
        memcpy(frame + 1, data + 6 + 7 * i, 7);
        vc_event(1, second_fc, 0x7e8, frame);
        vc_event(1, second_fc, 0x7e9, frame);
    }
    run(VIN_OK, 500000);
}
TEST(fragments_from_different_ecus_cannot_form_a_vin) {
    unsigned tx = request(false);
    vc_event(1, tx, 0x7e8, (uint8_t[8]){0x10, 20, 0x49, 2, 1, '1', 'H', 'G'});
    unsigned control = fc(0x7e8);
    vc_event(1, control, 0x7e9,
             (uint8_t[8]){0x21, 'E', 'J', '6', '6', '2', '2', 'T'});
    run(VIN_INVALID, 500000);
}
TEST(a_partial_ecu_reply_cannot_be_hidden_by_another_complete_vin) {
    unsigned tx = request(false);
    vin_reply(tx, 0x7e8, "1HGEJ6622TA000001");
    vc_event(1, vc.expected_count, 0x7e9,
             (uint8_t[8]){0x10, 20, 0x49, 2, 1, '1', 'H', 'G'});
    fc(0x7e9);
    run(VIN_INVALID, 500000);
}
TEST(pending_is_per_ecu_and_does_not_admit_new_sources_after_the_window) {
    unsigned tx = request(false);
    vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 9, 0x78});
    vc_event(1, tx, 0x7e9, (uint8_t[8]){3, 0x7f, 9, 0x31})->delay = 600;
    run(VIN_CONFLICT, 500000);
}
TEST(pending_never_renews_its_fixed_completion_cap_or_retransmits) {
    for (unsigned repeated = 0; repeated < 2; ++repeated) {
        td_setup();
        unsigned tx = request(false);
        vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 9, 0x78});
        if (repeated)
            for (unsigned i = 0; i < 6; ++i)
                vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 9, 0x78})->delay =
                    900;
        run(VIN_TIMEOUT, 500000);
        int64_t elapsed = esp_timer_get_time() - vc.tx_end;
        TEST_ASSERT(elapsed >= 5000000 && elapsed < 5020000);
        TEST_ASSERT_EQUAL_INT(1, vc.sends);
    }
}
TEST(a_pending_ecu_can_complete_without_extending_another_ecus_gap) {
    unsigned tx = request(false);
    vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 9, 0x78});
    unsigned first = vin_reply(tx, 0x7e8, "1HGEJ6622TA000001");
    vc.events[first].delay = 4900;
    run(VIN_OK, 500000);
    td_setup();
    tx = request(false);
    vc_event(1, tx, 0x7e8, (uint8_t[8]){3, 0x7f, 9, 0x78});
    first = vin_reply(tx, 0x7e9, "1HGEJ6622TA000001");
    vc.events[first + 1].delay = 1001;
    run(VIN_INVALID, 500000);
}
TEST(segmented_data_keeps_its_interframe_timer_after_the_initial_window) {
    unsigned tx = request(false);
    unsigned first = vin_reply(tx, 0x7e8, "1HGEJ6622TA000001");
    /* Leave room for the fake clock's one microsecond per timer read. */
    vc.events[first].delay = 490;
    vc.events[first + 1].delay = 900;
    vc.events[first + 2].delay = 900;
    run(VIN_OK, 500000);
    TEST_ASSERT(fake_clock_ms() > 2000);
}
TEST(malformed_prefix_length_sequence_and_duplicate_completion_stop) {
    for (unsigned fault = 0; fault < 5; ++fault) {
        td_setup();
        unsigned tx = request(false);
        unsigned first = vin_reply(tx, 0x7e8, "1HGEJ6622TA000001");
        if (fault == 0)
            vc.events[first].frame.data[3] = 3;
        if (fault == 1)
            vc.events[first].frame.data[1] = 21;
        if (fault == 2)
            vc.events[first + 1].frame.data[0] = 0x22;
        if (fault == 3)
            vc.events[first + 1].stale = true;
        if (fault == 4)
            vc_event(1, vc.expected_count, 0x7e8,
                     (uint8_t[8]){3, 0x7f, 9, 0x31});
        run(fault >= 3 ? VIN_CONFLICT : VIN_INVALID, 500000);
        if (fault < 2)
            TEST_ASSERT_EQUAL_INT(1, vc.sends); /* Unqualified FF gets no FC. */
    }
}
TEST(stale_future_lost_and_wrong_width_frames_never_publish) {
    for (unsigned fault = 0; fault < 5; ++fault) {
        td_setup();
        unsigned tx = request(false);
        unsigned first = vin_reply(tx, 0x7e8, "1HGEJ6622TA000001");
        if (fault == 0)
            vc.events[first].stale = true;
        if (fault == 1)
            vc.events[first].future = true;
        if (fault == 2)
            vc.events[first].lost = true;
        if (fault == 3)
            vc.events[first].status = BUS_RX_BUFFER_OVERFLOW;
        if (fault == 4)
            vc.events[first].frame.id = RX29(0x10);
        run(fault == 2 || fault == 3 ? VIN_IO_ERROR : VIN_CONFLICT, 500000);
    }
}
TEST(invalid_vin_content_is_terminal_and_does_not_try_the_other_width) {
    const char *const bad[] = {"1HGEJ6620TA000001", "1OGEJ662XTA000001"};
    for (unsigned i = 0; i < 2; ++i) {
        td_setup();
        vin_reply(request(false), 0x7e8, bad[i]);
        run(VIN_NEEDS_CORRECTION, 500000);
        TEST_ASSERT_EQUAL_INT(2, vc.sends);
    }
}
TEST(missing_ack_stalled_tx_and_lifetime_loss_never_look_absent) {
    for (unsigned fault = 0; fault < 4; ++fault) {
        td_setup();
        request(false);
        if (fault == 0)
            vc.fail_tx = 1;
        if (fault == 1)
            vc.stall_tx = 1;
        if (fault == 2)
            vc.cancel_at = 100;
        if (fault == 3)
            vc.abort_at = 100;
        run(fault < 2 ? VIN_IO_ERROR : VIN_CANCELLED, 500000);
        TEST_ASSERT_FALSE(vc.held);
        TEST_ASSERT_EQUAL_INT(1, vc.sends);
    }
}
TEST(failed_close_or_changed_requester_discards_even_a_complete_vin) {
    for (unsigned lost = 0; lost < 2; ++lost) {
        td_setup();
        vin_reply(request(false), 0x7e8, "1HGEJ6622TA000001");
        if (lost)
            vc.lose_close = 1;
        else
            vc.fail_close = 1;
        run(lost ? VIN_CANCELLED : VIN_IO_ERROR, 500000);
        TEST_ASSERT_EQUAL_INT(!lost, vc.held);
    }
}
TEST(existing_claims_aux_and_invalid_observations_never_send) {
    for (unsigned fault = 0; fault < 5; ++fault) {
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
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(fault < 2    ? VIN_BUSY
                              : fault == 2 ? VIN_INVALID
                              : fault == 3 ? VIN_TIMEOUT
                                           : VIN_CANCELLED,
                              obd_can_read(&seen, &out));
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
        TEST_ASSERT_EQUAL_INT(0, vc.opens);
        TEST_ASSERT_EQUAL_INT(0, vc.sends);
    }
}
TEST(driver_timestamp_rollover_during_mode09_reassembly_is_valid) {
    fake_clock_advance_ms(UINT32_MAX / 1000 - 3);
    vin_reply(request(false), 0x7e8, "1HGEJ6622TA000001");
    run(VIN_OK, 500000);
}
