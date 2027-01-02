/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_lighting_internal.h"

#include "micu_harness.h"

static micu_result_t scan_for(micu_family_t family, uint8_t gateway) {
    return (micu_result_t){
        .family = family,
        .gateway = gateway,
        .roster_complete = true,
        .tag_count = family == MICU_CLASSIC ? 36 : 0,
        .identities = {{.address = gateway, .id = {1}}},
        .identity_count = 1,
    };
}

static void child(micu_result_t *scan, uint8_t address) {
    scan->tags[scan->identity_count - 1] = address;
    if (scan->family == MICU_COUNTED)
        ++scan->tag_count;
    scan->identities[scan->identity_count++] =
        (micu_identity_t){.address = address, .id = {address}};
}

static void check_routes(const micu_result_t *scan, uint8_t direct, bool pair) {
    const char *names[] = {"headlight", "high",   "parking", "left",
                           "right",     "hazard", "drl"};
    const uint8_t ids[] = {0x1c, 0x1d, 0x25, 0x0a, 0x0b, 0x08, 0x1d};
    const uint8_t relay_ids[] = {4, 5, 6, 0, 0, 0, 0x0a};
    const uint8_t items[] = {9, 12, 13, 4, 5, 6, 15};
    micu_lighting_route_t routes[MICU_LIGHTING_COUNT];
    TEST_ASSERT_EQUAL_INT(7, micu_lighting_preview(scan, routes));
    for (size_t i = 0; i < 7; ++i) {
        bool relay = pair && relay_ids[i];
        TEST_ASSERT_EQUAL_INT(i, micu_light_from_name(names[i]));
        TEST_ASSERT_EQUAL_INT(items[i] - (scan->family == MICU_COUNTED),
                              routes[i].item);
        uint8_t record[8],
            expected[8] = {0x30, relay ? relay_ids[i] : ids[i], 15};
        if (i == 3 || i == 4)
            expected[2] = 5;
        if (i == 6 && !relay) {
            expected[2] = 0;
            expected[3] = 1;
        }
        micu_lighting_record(&routes[i], record);
        TEST_ASSERT_EQUAL_MEM(expected, record, sizeof record);
        TEST_ASSERT_EQUAL_STRING(names[i], routes[i].name);
        TEST_ASSERT_EQUAL_INT(relay ? 0x11 : direct, routes[i].target);
        TEST_ASSERT_EQUAL_INT(relay ? relay_ids[i] : ids[i],
                              routes[i].local_id);
        TEST_ASSERT_EQUAL_INT(scan->family == MICU_CLASSIC ? 0
                              : i == 6                     ? 2
                                                           : 1,
                              routes[i].min_level);
        TEST_ASSERT_EQUAL_INT(scan->family == MICU_CLASSIC && i == 6,
                              routes[i].validation_required);
    }
}

TEST(classic_driver_precedes_gateway_and_signals_never_follow_relay) {
    const uint8_t gateways[] = {0x13, 0x18, 0x17, 0x10};
    for (size_t i = 0; i < sizeof gateways; ++i) {
        micu_result_t scan = scan_for(MICU_CLASSIC, gateways[i]);
        check_routes(&scan, gateways[i], false);
        if (scan.gateway != 0x13)
            child(&scan, 0x13);
        child(&scan, 0x11);
        check_routes(&scan, 0x13, false);
        child(&scan, 0x30);
        check_routes(&scan, 0x13, true);
    }
}

TEST(classic_dde_selects_relay_without_pw_but_pw_alone_redirects_only_drl) {
    micu_result_t scan = scan_for(MICU_CLASSIC, 0x10);
    scan.slow = true;
    child(&scan, 0x35);
    child(&scan, 0x11);
    check_routes(&scan, 0x10, true);

    scan = scan_for(MICU_CLASSIC, 0x13);
    child(&scan, 0x30);
    micu_lighting_route_t routes[MICU_LIGHTING_COUNT];
    TEST_ASSERT_EQUAL_INT(7, micu_lighting_preview(&scan, routes));
    TEST_ASSERT_EQUAL_INT(0x11, routes[MICU_DRL].target);
    TEST_ASSERT_EQUAL_INT(0x0a, routes[MICU_DRL].local_id);
    for (size_t i = 0; i < 6; ++i) {
        TEST_ASSERT(strcmp(routes[i].name, "drl"));
        TEST_ASSERT_EQUAL_INT(0x13, routes[i].target);
    }
}

TEST(counted_needs_both_roles_and_keeps_signals_on_the_original_gateway) {
    const uint8_t gateways[] = {0x10, 0x18};
    for (size_t i = 0; i < sizeof gateways; ++i) {
        micu_result_t scan = scan_for(MICU_COUNTED, gateways[i]);
        scan.slow = scan.gateway == 0x10;
        check_routes(&scan, gateways[i], false);
        child(&scan, i ? 0x30 : 0x11);
        check_routes(&scan, gateways[i], false);
        child(&scan, i ? 0x11 : 0x30);
        check_routes(&scan, gateways[i], true);
    }
}

TEST(classic_missing_target_and_counted_registration_are_distinct) {
    micu_lighting_route_t routes[MICU_LIGHTING_COUNT];
    micu_result_t scan = scan_for(MICU_CLASSIC, 0x18);
    scan.tags[35] = 0x13;
    check_routes(&scan, 0x13, false);
    scan.driver_removed = true;
    TEST_ASSERT_EQUAL_INT(7, micu_lighting_preview(&scan, routes));
    for (size_t i = 0; i < 7; ++i) {
        bool signal = i >= MICU_LEFT && i <= MICU_HAZARD;
        TEST_ASSERT_EQUAL_INT(signal ? 0x18 : 0x13, routes[i].target);
    }
    scan.tags[35] = 0x35;
    check_routes(&scan, 0x18, true);
    scan = scan_for(MICU_COUNTED, 0x18);
    child(&scan, 0x30);
    scan.tags[scan.tag_count++] = 0x11;
    /* A failed probe leaves a counted tag without a registered link. */
    check_routes(&scan, 0x18, false);
    child(&scan, 0x11);
    scan.tags[0] = 0xbc;
    scan.tag_count = 1;
    check_routes(&scan, 0x18, true);
}

TEST(unresolved_scans_cannot_supply_lighting_candidates) {
    micu_lighting_route_t routes[MICU_LIGHTING_COUNT];
    micu_result_t scan = scan_for(MICU_COUNTED, 0x18);
    TEST_ASSERT_EQUAL_INT(0, micu_lighting_preview(NULL, routes));
    TEST_ASSERT_EQUAL_INT(0, micu_lighting_preview(&scan, NULL));
    scan.roster_complete = false;
    TEST_ASSERT_EQUAL_INT(0, micu_lighting_preview(&scan, routes));
    scan.roster_complete = true;
    scan.identity_conflict = true;
    TEST_ASSERT_EQUAL_INT(0, micu_lighting_preview(&scan, routes));
    scan.identity_conflict = false;
    scan.slow = true;
    TEST_ASSERT_EQUAL_INT(0, micu_lighting_preview(&scan, routes));
    scan.slow = false;
    scan.tag_count = 32;
    TEST_ASSERT_EQUAL_INT(0, micu_lighting_preview(&scan, routes));
    scan.tag_count = 0;
    scan.identity_count = 10;
    TEST_ASSERT_EQUAL_INT(0, micu_lighting_preview(&scan, routes));
    scan.identity_count = 1;
    memset(scan.identities[0].id, 0xff, 6);
    TEST_ASSERT_EQUAL_INT(0, micu_lighting_preview(&scan, routes));
}

static void identity_read(uint8_t a, const char *id) {
    uint8_t pdu[8] = {0x61, 0x14};
    memcpy(pdu + 2, id, 6);
    packet(a, request(a, 0x14), pdu, sizeof pdu);
}

static void discover_classic(const char *id, bool pair) {
    start();
    positive(0x13, 0, 1);
    positive(0x13, 1, 0);
    request(0x13, 2);
    REPLY(0x13, 1100, 0x61, 2, pair ? 0x30 : 0, pair ? 0x11 : 0, 0, 0, 0, 0);
    for (uint8_t page = 3; page <= 7; ++page)
        positive(0x13, page, 0);
    identity_read(0x13, id);
    if (pair) {
        identity_read(0x11, "\x03\0\0\x01\0\0");
        identity_read(0x30, "125TV0");
    }
    add(CLOSE);
}

static void discover_counted(uint8_t a, bool pair) {
    family = MICU_COUNTED;
    start();
    if (a == 0x18)
        negative(0x10, 0);
    positive(a, 0, 1);
    positive(a, 0x14, 1);
    identity_read(a, a == 0x10 ? "140T5A" : "160TBA");
    positive(a, 1, pair ? 2 : 0);
    if (pair) {
        request(a, 2);
        REPLY(a, 2000, 0x61, 2, 0x11, 0x30, 0, 0, 0, 0);
        positive(0x11, 0x14, 1);
        identity_read(0x11, "165TZ5");
        positive(0x30, 0x14, 2);
        negative(0x30, 0x14);
    }
    add(CLOSE);
}

static event_t *action(uint8_t a, uint8_t local, uint8_t value, uint8_t flag) {
    event_t *e = add(ACTION);
    e->frame =
        (micu_frame_t){.len = local ? 13 : 6,
                       .bytes = {0x80, a, 0xf0, local ? 8 : 1,
                                 local ? 0x30 : 0x20, local, value, flag}};
    for (size_t i = 0; i < e->frame.len - 1; ++i)
        e->frame.bytes[e->frame.len - 1] += e->frame.bytes[i];
    return e;
}

static micu_rx_t dialog(void *ctx, const micu_lighting_route_t *route,
                        uint32_t until, uint32_t idle_ms, micu_frame_t *frame) {
    frame->elapsed_us = until;
    if (until) {
        if (cursor < used && events[cursor].op == RX)
            return receive(ctx, MICU_WINDOW_WIRE, until, frame);
        return MICU_RX_WINDOW_END;
    }
    event_t *e = take(DIALOG);
    TEST_ASSERT_EQUAL_INT(e->address, route->target);
    TEST_ASSERT_EQUAL_INT(e->deadline, idle_ms);
    if (e->fail)
        return MICU_RX_CANCELLED;
    if (cursor < used && events[cursor].op == RX)
        return receive(ctx, MICU_WINDOW_WIRE, 0, frame);
    return MICU_RX_WINDOW_END;
}

static void release(uint8_t target) {
    event_t *e = add(DIALOG);
    e->address = target;
    e->deadline = family == MICU_COUNTED ? 2000 : target == 0x11 ? 0 : 2500;
    action(target, 0, 0, 0);
}

static micu_lighting_result_t run(micu_light_t light, micu_status_t status) {
    result.gateway = 0;
    micu_lighting_request_t q = {
        .family = family, .light = light, .level = 2, .validated = true};
    micu_lighting_result_t out;
    TEST_ASSERT_EQUAL_INT(status,
                          micu_lighting_run(&q, &transcript, dialog, &out));
    TEST_ASSERT_EQUAL_INT(used, cursor);
    return out;
}

TEST(access_is_checked_before_claiming_a_bus) {
    micu_lighting_result_t out;
    micu_lighting_request_t q = {.family = MICU_CLASSIC, .light = MICU_DRL};
    TEST_ASSERT_EQUAL_INT(MICU_REJECTED,
                          micu_lighting_run(&q, &transcript, dialog, &out));
    TEST_ASSERT_EQUAL_STRING("validation_required", out.outcome);
    q.family = MICU_COUNTED;
    q.validated = true;
    for (int level = 0; level <= 4; ++level) {
        if (level == 2 || level == 3)
            continue;
        q.level = level;
        TEST_ASSERT_EQUAL_INT(MICU_REJECTED,
                              micu_lighting_run(&q, &transcript, dialog, &out));
        TEST_ASSERT_EQUAL_STRING(level == 1 ? "insufficient_level"
                                            : "needs_user_level",
                                 out.outcome);
    }
    TEST_ASSERT_EQUAL_INT(MICU_LIGHTING_COUNT, micu_light_from_name("fog"));
    run(MICU_LIGHTING_COUNT, MICU_INVALID);
}

TEST(classic_reopens_without_local_zero_and_accepts_positive_prefixes) {
    discover_classic("080TA0", false);
    start();
    action(0x13, 0x1d, 0, 1);
    REPLY(0x13, 650, 0x7f, 0x30, 0x78);
    REPLY(0x13, 2000, 0x70, 0x1d, 0xab)->elapsed_us = 1500000;
    release(0x13);
    REPLY(0x13, 650, 0x60, 0xcd);
    add(CLOSE);
    micu_lighting_result_t out = run(MICU_DRL, MICU_OK);
    TEST_ASSERT_EQUAL_STRING("MICU-001", out.binding.name);
    TEST_ASSERT_EQUAL_STRING("testing_dialog", out.outcome);
    TEST_ASSERT_EQUAL_STRING("released", out.release);
}

TEST(classic_retries_only_completed_negatives_and_releases_the_same_relay) {
    discover_classic("080TA0", true);
    start();
    for (int i = 0; i < 3; ++i) {
        action(0x11, 6, 15, 0);
        REPLY(0x11, 1100, 0x7f, 0x30, 0x21);
    }
    add(CLOSE);
    start();
    action(0x11, 6, 15, 0);
    REPLY(0x11, 1100, 0x7f, 0x30, 0x22);
    add(CLOSE);
    start();
    action(0x11, 6, 15, 0);
    REPLY(0x11, 1100, 0x70, 6);
    release(0x11);
    REPLY(0x11, 1100, 0x7f, 0x20, 0x21);
    action(0x11, 0, 0, 0);
    REPLY(0x11, 1100, 0x7f, 0x20, 0x22);
    add(CLOSE);
    micu_lighting_result_t out = run(MICU_PARKING, MICU_REJECTED);
    TEST_ASSERT_EQUAL_STRING("REL-0002", out.binding.name);
    TEST_ASSERT_EQUAL_INT(0, out.nrc);
    TEST_ASSERT_EQUAL_INT(0x22, out.release_nrc);
    TEST_ASSERT_EQUAL_STRING("release_failed", out.release);
}

TEST(classic_dde_or_pw_alone_can_address_a_relay_without_a_child_alias) {
    for (int drl = 0; drl < 2; ++drl) {
        td_setup();
        uint8_t role = drl ? 0x30 : 0x35, local = drl ? 0x0a : 5;
        unsigned ms = drl ? 650 : 1100;
        start();
        positive(0x13, 0, 1);
        for (uint8_t page = 1; page <= 7; ++page)
            positive(0x13, page, page == 2 ? role : 0);
        identity_read(0x13, "080TA0");
        negative(role, 0x14);
        add(CLOSE);

        start();
        action(0x11, local, 15, 0);
        REPLY(0x11, ms, 0x70, local);
        release(0x11);
        REPLY(0x11, ms, 0x60);
        add(CLOSE);
        micu_lighting_result_t out = run(drl ? MICU_DRL : MICU_HIGH, MICU_OK);
        TEST_ASSERT_EQUAL_INT(0x11, out.route.target);
        TEST_ASSERT_EQUAL_STRING("", out.binding.name);
    }
}

TEST(classic_unknown_template_preserves_the_selected_target) {
    discover_classic("??????", false);
    start();
    action(0x13, 0x0a, 5, 0);
    REPLY(0x13, 1100, 0x70, 0x0a);
    release(0x13);
    REPLY(0x13, 1100, 0x60);
    add(CLOSE);
    micu_lighting_result_t out = run(MICU_LEFT, MICU_OK);
    TEST_ASSERT_EQUAL_STRING("", out.binding.name);
}

TEST(classic_uncertain_writes_and_terminal_negatives_never_start_a_dialog) {
    discover_classic("080TA0", false);
    start();
    action(0x13, 0x0a, 5, 0)->fail = true;
    add(CLOSE);
    TEST_ASSERT_EQUAL_STRING("not_reached",
                             run(MICU_LEFT, MICU_IO_ERROR).release);
    td_setup();
    discover_classic("080TA0", false);
    start();
    action(0x13, 0x0a, 5, 0);
    REPLY(0x13, 1100, 0x7f, 0x30, 0x10);
    add(CLOSE);
    TEST_ASSERT_EQUAL_STRING("status_100",
                             run(MICU_LEFT, MICU_REJECTED).outcome);
}

TEST(counted_factory_vid_precedes_start_and_relay_vid_follows_it) {
    discover_counted(0x18, true);
    add(OPEN);
    negative(0x18, 0x14);
    add(FAST);
    REPLY(0x46, 650, 0x7f, 0x81, 0x22);
    identity_read(0x11, "165TZ5");
    action(0x11, 0x0a, 15, 0);
    REPLY(0x11, 1500, 0x7f, 0x21, 0x78);
    REPLY(0x11, 5012, 0x7f, 0x30, 0x78)->elapsed_us = 3000999;
    REPLY(0x11, 8000, 0x70, 0x0a)->elapsed_us = 7900000;
    release(0x11);
    REPLY(0x11, 1500, 0x60);
    add(CLOSE);
    micu_lighting_result_t out = run(MICU_DRL, MICU_OK);
    TEST_ASSERT_EQUAL_STRING("EV_A_313635545A35_BV_RELAY", out.binding.name);
    TEST_ASSERT_EQUAL_STRING("testing", out.outcome);
    TEST_ASSERT_EQUAL_STRING("stop_positive", out.release);
}

TEST(counted_discovery_variant_cannot_replace_a_missing_function_variant) {
    for (int relay = 0; relay <= 1; ++relay) {
        td_setup();
        discover_counted(0x10, relay);
        add(OPEN);
        identity_read(0x10, "??????");
        if (relay) {
            add(FAST);
            REPLY(0x46, 650, 0xc1, 0, 0);
            negative(0x11, 0x14);
        }
        add(CLOSE);
        TEST_ASSERT_EQUAL_STRING("unmatched_function_vid",
                                 run(MICU_HIGH, MICU_BAD_IDENTITY).outcome);
    }
}

static void counted_signal(void) {
    discover_counted(0x10, true);
    add(OPEN);
    identity_read(0x10, "140T5A");
    add(FAST);
    REPLY(0x46, 650, 0xc1, 0xda, 0x8f);
    action(0x10, 8, 15, 0);
}

TEST(counted_requires_exact_width_echo_route_sid_checksum_and_deadline) {
    for (int fault = 0; fault < 7; ++fault) {
        td_setup();
        counted_signal();
        switch (fault) {
        case 0:
            REPLY(0x10, 1500, 0x70, 8, 0);
            break;
        case 1:
            REPLY(0x10, 1500, 0x70, 9);
            break;
        case 2:
            REPLY(0x11, 1500, 0x70, 8);
            break;
        case 3:
            REPLY(0x10, 1500, 0x7f, 0x20, 0x31);
            break;
        case 4:
            REPLY(0x10, 1500, 0x70, 8)->bytes[5] ^= 1;
            break;
        case 5:
            REPLY(0x10, 1500, 0x70, 8)->elapsed_us = 1500000;
            break;
        case 6:
            add(LOST)->deadline = 1500;
            break;
        }
        add(CLOSE);
        micu_lighting_result_t out =
            run(MICU_HAZARD, fault < 5 ? MICU_BAD_FRAME : MICU_IO_ERROR);
        TEST_ASSERT_EQUAL_STRING("unresolved", out.outcome);
    }
}

TEST(counted_negative_outcomes_and_release_are_independent) {
    const uint8_t codes[] = {0x11, 0x31, 0x22};
    for (unsigned i = 0; i < sizeof codes; ++i) {
        td_setup();
        counted_signal();
        REPLY(0x10, 1500, 0x7f, 0x30, codes[i]);
        add(CLOSE);
        micu_lighting_result_t out = run(MICU_HAZARD, MICU_REJECTED);
        TEST_ASSERT_EQUAL_STRING(i < 2 ? "unsupported" : "failed", out.outcome);
        TEST_ASSERT_EQUAL_STRING("not_reached", out.release);
    }
    td_setup();
    counted_signal();
    REPLY(0x10, 1500, 0x70, 8);
    release(0x10);
    REPLY(0x10, 1500, 0x7f, 0x20, 0x31);
    add(CLOSE);
    TEST_ASSERT_EQUAL_STRING("stop_negative",
                             run(MICU_HAZARD, MICU_REJECTED).release);
}

TEST(dialog_loss_and_cleanup_failure_cannot_report_success) {
    counted_signal();
    REPLY(0x10, 1500, 0x70, 8);
    event_t *e = add(DIALOG);
    e->address = 0x10;
    e->deadline = 2000;
    e->fail = true;
    add(CLOSE);
    TEST_ASSERT_EQUAL_STRING("not_reached",
                             run(MICU_HAZARD, MICU_CANCELLED).release);
    td_setup();
    counted_signal();
    REPLY(0x10, 1500, 0x70, 8);
    release(0x10);
    add(LOST)->deadline = 1500;
    add(CLOSE)->fail = true;
    TEST_ASSERT_EQUAL_STRING("stop_result_unconfirmed",
                             run(MICU_HAZARD, MICU_CLOSE_FAILED).release);
}

TEST(slow_classic_repeats_the_handshake_on_the_fresh_lighting_channel) {
    const uint8_t gateways[] = {0x13, 0x18, 0x17, 0x10};
    for (size_t i = 0; i < sizeof gateways; ++i) {
        start();
        negative(gateways[i], 0);
        add(i == 3 ? SLOW : CLOSE);
    }
    for (int page = 1; page <= 7; ++page)
        positive(0x10, page, 0);
    identity_read(0x10, "\x03\0\0\x01\0\0");
    add(CLOSE);
    add(OPEN);
    add(SLOW);
    action(0x10, 0x1c, 15, 0);
    REPLY(0x10, 1100, 0x70, 0x1c);
    release(0x10);
    REPLY(0x10, 1100, 0x60);
    add(CLOSE);
    TEST_ASSERT_TRUE(run(MICU_HEADLIGHT, MICU_OK).slow);
}

TEST(slow_counted_detection_still_uses_a_fresh_fast_entry) {
    family = MICU_COUNTED;
    add(OPEN);
    add(FAST);
    REPLY(0x46, 650, 0x7f, 0x81, 0x22);
    add(CLOSE);
    add(OPEN);
    add(SLOW);
    add(START);
    REPLY(0x46, 1500, 0xc1, 0xda, 0x8f);
    positive(0x10, 0x14, 1);
    negative(0x10, 0x14);
    positive(0x10, 1, 0);
    add(CLOSE);
    add(OPEN);
    identity_read(0x10, "140T5A");
    add(FAST);
    REPLY(0x46, 650, 0xc1, 0, 0);
    action(0x10, 0x0b, 5, 0);
    REPLY(0x10, 1500, 0x70, 0x0b);
    add(DIALOG)->address = 0x10;
    action(0x10, 0, 0, 0);
    REPLY(0x10, 1500, 0x7f, 0x20, 0x78);
    REPLY(0x10, 5012, 0x60);
    add(CLOSE);
    TEST_ASSERT_TRUE(run(MICU_RIGHT, MICU_OK).slow);
}

TEST(
    classic_reopen_budget_stops_after_three_attempts_and_stops_on_close_failure) {
    for (int fail = 0; fail <= 1; ++fail) {
        td_setup();
        discover_classic("080TA0", false);
        for (int i = 0; i < (fail ? 1 : 3); ++i) {
            start();
            action(0x13, 0x1d, 15, 0);
            REPLY(0x13, 1100, 0x7f, 0x30, 0x36);
            add(CLOSE)->fail = fail;
        }
        micu_lighting_result_t out =
            run(MICU_HIGH, fail ? MICU_CLOSE_FAILED : MICU_REJECTED);
        TEST_ASSERT_EQUAL_STRING("unsupported", out.outcome);
        TEST_ASSERT_EQUAL_INT(MICU_NOT_SENT, out.release_tx);
    }
}

TEST(counted_entry_checks_the_wire_sid_and_never_recovers_on_a_function_error) {
    for (int fault = 0; fault < 3; ++fault) {
        td_setup();
        discover_counted(0x10, false);
        add(OPEN);
        identity_read(0x10, "140T5A");
        add(FAST);
        REPLY(0x46, 650, 0x7f, 0x21, 0x78);
        if (fault == 0)
            REPLY(0x46, 5012, 0x7f, 0x21, 0x22);
        else
            add(fault == 1 ? SERVICE_ERROR : LOST)->deadline = 5012;
        add(CLOSE);
        micu_lighting_result_t out =
            run(MICU_HIGH, fault == 0   ? MICU_BAD_FRAME
                           : fault == 1 ? MICU_REJECTED
                                        : MICU_IO_ERROR);
        TEST_ASSERT_EQUAL_INT(MICU_LIGHT_SKIPPED, out.start_state);
    }
}

TEST(counted_lighting_checks_physical_time_from_the_first_read) {
    for (unsigned step = 0; step < 4; ++step) {
        td_setup();
        family = MICU_COUNTED;
        start();
        const uint8_t locals[] = {0, 0x14, 0x14, 1};
        for (unsigned i = 0; i < step; ++i)
            positive(0x10, locals[i], 1);
        unsigned ms = request(0x10, locals[step]);
        micu_frame_t *pending = REPLY(0x10, ms, 0x7f, 0x99, 0x78);
        pending->previous_poll_us = 31000;
        pending->elapsed_us = 127999;
        REPLY(0x10, 5127, 0x61, locals[step], 1, 0, 0, 0, 0, 0)->elapsed_us =
            5127000;
        add(CLOSE);
        run(MICU_HIGH, MICU_IO_ERROR);
    }
}

TEST(counted_function_vid_uses_received_time_for_pending_and_expiry) {
    for (int pending = 0; pending <= 1; ++pending) {
        td_setup();
        discover_counted(0x10, false);
        add(OPEN);
        request(0x10, 0x14);
        if (pending)
            REPLY(0x10, 1500, 0x7f, 0x99, 0x78)->elapsed_us = 127999;
        unsigned limit = pending ? 5127 : 1500;
        REPLY(0x10, limit, 0x61, 0x14, '1', '4', '0', 'T', '5', 'A')
            ->elapsed_us = limit * 1000;
        add(CLOSE);
        run(MICU_HEADLIGHT, MICU_IO_ERROR);
    }
}

TEST(classic_wrong_start_echo_is_unconfirmed_without_retry_or_release) {
    discover_classic("080TA0", false);
    start();
    action(0x13, 0x0a, 5, 0);
    REPLY(0x13, 1100, 0x70, 0x0b);
    add(CLOSE);
    micu_lighting_result_t out = run(MICU_LEFT, MICU_BAD_FRAME);
    TEST_ASSERT_EQUAL_INT(MICU_LIGHT_UNCERTAIN, out.start_state);
    TEST_ASSERT_EQUAL_INT(MICU_LIGHT_FAILED, out.release_state);
    TEST_ASSERT_EQUAL_INT(MICU_NOT_SENT, out.release_tx);
}

TEST(classic_pending_requires_a_later_millisecond_for_the_next_reply) {
    discover_classic("080TA0", false);
    start();
    action(0x13, 0x0a, 5, 0);
    REPLY(0x13, 1100, 0x7f, 0x30, 0x78)->elapsed_us = 13000;
    REPLY(0x13, 2000, 0x70, 0x0a)->elapsed_us = 13999;
    add(CLOSE);
    micu_lighting_result_t out = run(MICU_LEFT, MICU_IO_ERROR);
    TEST_ASSERT_EQUAL_INT(MICU_LIGHT_UNCERTAIN, out.start_state);
    TEST_ASSERT_EQUAL_INT(MICU_NOT_SENT, out.release_tx);
}

TEST(paired_terminals_invalidate_only_the_affected_operation) {
    for (int pair = 0; pair < 8; ++pair) {
        td_setup();
        counted_signal();
        bool stop = pair & 4;
        if (stop) {
            REPLY(0x10, 1500, 0x70, 8);
            release(0x10);
        }
        for (int i = 0; i < 2; ++i) {
            bool negative = pair & (1 << i);
            unsigned deadline = i && !stop && !(pair & 1) ? 0 : 1500;
            if (negative)
                REPLY(0x10, deadline, 0x7f, stop ? 0x20 : 0x30, 0x31);
            else if (stop)
                REPLY(0x10, deadline, 0x60);
            else
                REPLY(0x10, deadline, 0x70, 8);
            if (!stop && !i && !negative) {
                event_t *d = add(DIALOG);
                d->address = 0x10;
                d->deadline = 2000;
            }
        }
        if (!stop) {
            action(0x10, 0, 0, 0);
            REPLY(0x10, 1500, 0x60);
        }
        add(CLOSE);
        micu_lighting_result_t out = run(MICU_HAZARD, MICU_IO_ERROR);
        TEST_ASSERT_EQUAL_INT(stop ? MICU_LIGHT_ACK : MICU_LIGHT_UNCERTAIN,
                              out.start_state);
        TEST_ASSERT_EQUAL_INT(stop ? MICU_LIGHT_UNCERTAIN : MICU_LIGHT_ACK,
                              out.release_state);
        TEST_ASSERT_EQUAL_INT(MICU_SENT, out.release_tx);
    }
}

TEST(classic_conflict_cancels_retries_and_limits_cleanup_to_one_write) {
    discover_classic("080TA0", false);
    start();
    action(0x13, 0x0a, 5, 0);
    REPLY(0x13, 1100, 0x7f, 0x30, 0x21);
    REPLY(0x13, 1100, 0x70, 0x0a)->elapsed_us = 20000;
    REPLY(0x13, 75, 0x70, 0x0a)->elapsed_us = 30000;
    action(0x13, 0, 0, 0);
    REPLY(0x13, 1100, 0x7f, 0x20, 0x21);
    add(CLOSE);
    micu_lighting_result_t out = run(MICU_LEFT, MICU_IO_ERROR);
    TEST_ASSERT_EQUAL_INT(MICU_LIGHT_UNCERTAIN, out.start_state);
    TEST_ASSERT_EQUAL_INT(MICU_LIGHT_REJECTED, out.release_state);
}

TEST(foreign_pending_corrupt_or_excess_input_after_a_final_blocks_cleanup) {
    for (int fault = 0; fault < 4; ++fault) {
        td_setup();
        counted_signal();
        REPLY(0x10, 1500, 0x70, 8);
        event_t *d = add(DIALOG);
        d->address = 0x10;
        d->deadline = 2000;
        switch (fault) {
        case 0:
            REPLY(0x18, 0, 0x70, 8);
            break;
        case 1:
            REPLY(0x10, 0, 0x7f, 0x30, 0x78);
            break;
        case 2:
            REPLY(0x10, 0, 0x70, 8)->bytes[5] ^= 1;
            break;
        case 3:
            for (unsigned i = 0; i < 9; ++i)
                REPLY(0x10, i ? 32 : 0, 0x70, 8);
            break;
        }
        add(CLOSE);
        micu_lighting_result_t out = run(MICU_HAZARD, MICU_BAD_FRAME);
        TEST_ASSERT_EQUAL_INT(MICU_LIGHT_UNCERTAIN, out.start_state);
        TEST_ASSERT_EQUAL_INT(MICU_NOT_SENT, out.release_tx);
    }
}

TEST(late_start_after_release_invalidates_both_outcomes) {
    counted_signal();
    REPLY(0x10, 1500, 0x70, 8);
    release(0x10);
    REPLY(0x10, 1500, 0x60);
    REPLY(0x10, 1500, 0x70, 8)->elapsed_us = 1499000;
    add(CLOSE);
    micu_lighting_result_t out = run(MICU_HAZARD, MICU_BAD_FRAME);
    TEST_ASSERT_EQUAL_INT(MICU_LIGHT_UNCERTAIN, out.start_state);
    TEST_ASSERT_EQUAL_INT(MICU_LIGHT_UNCERTAIN, out.release_state);
    TEST_ASSERT_EQUAL_INT(MICU_SENT, out.release_tx);
}
