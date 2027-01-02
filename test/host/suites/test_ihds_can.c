/* SPDX-License-Identifier: GPL-3.0-only */
#include "ihds_can.h"
#include "vin_can_harness.h"

#define RX(src) (CAN_EFF_FLAG | 0x18daf100u | (src))

static void start(void) {
    vc_event(1, 0, 0x123, (uint8_t[8]){1});
    vc_write(CAN_EFF_FLAG | 0x18dbeff1u,
             (uint8_t[8]){2, 0x3e, 0, 0x55, 0x55, 0x55, 0x55, 0x55});
}

static vc_event_t *announce(uint8_t src) {
    return vc_event(2, 1, RX(src), (uint8_t[8]){2, 0x7e, 0, 0xaa});
}

static vc_event_t *negative(uint8_t src, uint8_t nrc) {
    return vc_event(2, 1, RX(src), (uint8_t[8]){3, 0x7f, 0x3e, nrc});
}

static ihds_inventory_t run(vin_status_t expected) {
    ihds_inventory_t out = {.readers = {0xff}, .count = 1, .gateway = true};
    TEST_ASSERT_EQUAL_INT(expected, ihds_can_inventory(&vc_owner, &out));
    TEST_ASSERT_EQUAL_INT(vc.expected_count, vc.sends);
    if (expected == VIN_OK)
        TEST_ASSERT_EQUAL_INT(vc.count, vc.next);
    else {
        TEST_ASSERT_EQUAL_INT(0, out.count);
        TEST_ASSERT_EQUAL_INT(0, out.readers[0]);
        TEST_ASSERT_FALSE(out.gateway);
    }
    TEST_ASSERT_EQUAL_INT(vc.opens, vc.closes);
    if (!vc.fail_close)
        TEST_ASSERT_FALSE(vc.held);
    return out;
}

TEST(quiet_500k_can_never_transmits_or_tries_250k) {
    run(VIN_ABSENT);
    TEST_ASSERT_EQUAL_INT(1, vc.opens);
    TEST_ASSERT_EQUAL_INT(500000, vc.config[0].bitrate);
    TEST_ASSERT_TRUE(vc.config[0].listen_only);
}

TEST(one_padded_request_after_passive_observation_and_no_retry_on_silence) {
    start();
    vc_event(2, 1, 0x321, (uint8_t[8]){1})->delay = 130;
    run(VIN_ABSENT);
    TEST_ASSERT_EQUAL_INT(2, vc.opens);
    TEST_ASSERT_TRUE(vc.config[0].listen_only);
    TEST_ASSERT_FALSE(vc.config[1].listen_only);
    TEST_ASSERT_EQUAL_INT(500000, vc.config[1].bitrate);
    int64_t elapsed = esp_timer_get_time() - vc.tx_end;
    TEST_ASSERT(elapsed >= 150000 && elapsed < 152000);
}

TEST(gateway_and_unknown_replies_are_distinct_from_silence) {
    start();
    announce(0xd2);
    run(VIN_UNRESOLVED);
    td_setup();
    start();
    announce(0xef);
    run(VIN_GATEWAY);
    td_setup();
    start();
    announce(0xd2);
    negative(0xef, 0x11);
    run(VIN_GATEWAY);
}

TEST(all_arrival_orders_and_duplicate_combinations_use_selector_priority) {
    static const uint8_t order[] = {0x0e, 0x10, 0x11, 0x07};
    /* Four announcements cover every permutation and every smaller set
     * with duplicate addresses. EF and D2 must never displace a reader. */
    for (unsigned pattern = 0; pattern < 256; ++pattern) {
        td_setup();
        start();
        announce(0xef);
        announce(0xd2);
        bool seen[4] = {0};
        for (unsigned i = 0; i < 4; ++i) {
            unsigned slot = (pattern >> (2 * i)) & 3;
            announce(order[slot]);
            seen[slot] = true;
        }
        ihds_inventory_t out = run(VIN_OK);
        TEST_ASSERT_TRUE(out.gateway);
        unsigned count = 0;
        for (unsigned i = 0; i < 4; ++i)
            if (seen[i]) {
                TEST_ASSERT_EQUAL_INT(order[i], out.readers[count]);
                ++count;
            }
        TEST_ASSERT_EQUAL_INT(count, out.count);
    }
}

TEST(terminal_negatives_and_duplicates_reload_p2_without_retransmitting) {
    start();
    announce(0x07)->delay = 149;
    announce(0x07)->delay = 149;
    negative(0x11, 0x21)->delay = 149;
    negative(0x10, 0x23)->delay = 149;
    negative(0x0e, 0x12)->delay = 149;
    ihds_inventory_t out = run(VIN_OK);
    TEST_ASSERT_FALSE(out.gateway);
    TEST_ASSERT_EQUAL_INT(4, out.count);
    TEST_ASSERT_EQUAL_MEM("\x0e\x10\x11\x07", out.readers, 4);
}

TEST(queued_rx_uses_the_recorded_instant_and_excludes_the_p2_boundary) {
    for (unsigned us = 149999; us <= 150000; ++us) {
        td_setup();
        start();
        announce(0x10)->tx_offset_us = us;
        run(us == 149999 ? VIN_OK : VIN_CONFLICT);
    }
}

TEST(pending_windows_are_exclusive_and_start_at_recorded_rx) {
    for (unsigned early = 0; early <= 1; ++early) {
        td_setup();
        start();
        negative(0x10, 0x78)->tx_offset_us = 100000;
        announce(0x10)->tx_offset_us = 100000 + 5050000 - early;
        run(early ? VIN_OK : VIN_CONFLICT);

        td_setup();
        start();
        for (unsigned i = 0; i < 4; ++i)
            negative(0x10, 0x78)->tx_offset_us = 100000 + i * 5000000;
        announce(0x10)->tx_offset_us = 100000 + 20000000 - early;
        run(early ? VIN_OK : VIN_CONFLICT);
    }
}

TEST(pending_renews_p2_star_across_clock_wrap_and_completes_per_ecu) {
    fake_clock_advance_ms(4294000);
    start();
    negative(0x0e, 0x78);
    negative(0x0e, 0x78)->delay = 4900;
    negative(0x10, 0x78);
    negative(0x10, 0x78);
    negative(0x10, 0x11)->delay = 4900;
    announce(0x0e)->delay = 100;
    ihds_inventory_t out = run(VIN_OK);
    TEST_ASSERT_EQUAL_INT(2, out.count);
    TEST_ASSERT_EQUAL_MEM("\x0e\x10", out.readers, 2);
}

TEST(another_ecu_reloads_one_link_timer_without_resolving_pending) {
    for (unsigned ms = 149; ms <= 151; ++ms) {
        td_setup();
        start();
        negative(0x0e, 0x78);
        announce(0x11)->delay = 4800;
        announce(0x0e)->delay = ms;
        ihds_inventory_t out = run(ms == 149   ? VIN_OK
                                   : ms == 150 ? VIN_CONFLICT
                                               : VIN_IO_ERROR);
        if (ms == 149)
            TEST_ASSERT_EQUAL_MEM("\x0e\x11", out.readers, 2);
    }
}

TEST(stranded_pending_even_from_an_unknown_ecu_blocks_partial_results) {
    start();
    announce(0x10);
    negative(0xd2, 0x78);
    run(VIN_IO_ERROR);
    int64_t elapsed = esp_timer_get_time() - vc.tx_end;
    TEST_ASSERT(elapsed >= 5052000 && elapsed < 5054000);
}

TEST(a_later_pending_reply_reopens_only_its_own_address) {
    start();
    announce(0x0e);
    negative(0x0e, 0x78);
    announce(0x10);
    run(VIN_IO_ERROR);
    td_setup();
    start();
    announce(0x0e);
    negative(0x0e, 0x78);
    announce(0x10);
    negative(0x0e, 0x21);
    ihds_inventory_t out = run(VIN_OK);
    TEST_ASSERT_EQUAL_INT(2, out.count);
    TEST_ASSERT_EQUAL_MEM("\x0e\x10", out.readers, 2);
}

TEST(the_first_pending_reply_sets_a_fixed_twenty_second_limit) {
    start();
    negative(0x10, 0x78)->delay = 100;
    for (unsigned i = 0; i < 4; ++i)
        negative(0x10, 0x78)->delay = 4900;
    announce(0x10)->delay = 500;
    run(VIN_IO_ERROR);
    int64_t elapsed = esp_timer_get_time() - vc.tx_end;
    TEST_ASSERT(elapsed >= 20100000 && elapsed < 20102000);
}

TEST(continuous_terminal_duplicates_cannot_hold_the_bus_indefinitely) {
    start();
    for (unsigned i = 0; i < 150; ++i)
        announce(0x11)->delay = 145;
    run(VIN_IO_ERROR);
    TEST_ASSERT(fake_clock_ms() <= 20010);
}

TEST(malformed_or_unrelated_replies_invalidate_a_partial_inventory) {
    static const uint8_t invalid[][8] = {
        {1, 0x7e, 0},       {2, 0x7e, 1},       {3, 0x7f, 0x22, 0x78},
        {3, 0x7f, 0x3e, 0}, {0x10, 0x14, 0x62}, {2, 0x50, 0}};
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        td_setup();
        start();
        announce(0x10);
        vc_event(2, 1, RX(0x11), invalid[i]);
        run(VIN_INVALID);
    }
    td_setup();
    start();
    announce(0x10)->frame.dlc = 3;
    run(VIN_INVALID);
}

TEST(competing_diagnostics_before_or_after_tx_stop_inventory) {
    vc_event(1, 0, 0x123, (uint8_t[8]){1});
    vc_event(2, 0, 0x7e8, (uint8_t[8]){1})->delay = 0;
    run(VIN_CONFLICT);
    td_setup();
    start();
    announce(0x10)->frame.id = CAN_EFF_FLAG | 0x18da10f1u;
    run(VIN_CONFLICT);
    td_setup();
    start();
    announce(0x10)->frame.id = 0x7e8;
    run(VIN_CONFLICT);
}

TEST(stale_future_or_lost_frames_never_publish) {
    start();
    announce(0x10)->stale = true;
    run(VIN_CONFLICT);
    td_setup();
    start();
    announce(0x10)->future = true;
    run(VIN_CONFLICT);
    td_setup();
    start();
    announce(0x10)->lost = true;
    run(VIN_IO_ERROR);
}

TEST(failed_send_cancellation_and_dirty_close_never_publish) {
    start();
    vc.fail_tx = 1;
    run(VIN_IO_ERROR);
    td_setup();
    start();
    announce(0x10);
    vc.abort_at = 30;
    run(VIN_CANCELLED);
    td_setup();
    start();
    negative(0x10, 0x78);
    vc.cancel_at = 2000;
    run(VIN_CANCELLED);
    td_setup();
    start();
    announce(0x10);
    vc.lose_close = 2;
    run(VIN_CANCELLED);
    td_setup();
    start();
    announce(0x10);
    vc.fail_close = 2;
    run(VIN_IO_ERROR);
}
