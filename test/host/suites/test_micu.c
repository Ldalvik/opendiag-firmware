/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu.h"

#include <string.h>
#include "td_test.h"

/* One ordered transcript covers both the wire and the claim boundary.
 * A second wake on the shared path, premature release, or any unplanned
 * transmission fails at the next event. */
enum op {
    OPEN,
    RESET,
    CLOSE,
    FAST,
    SLOW,
    START,
    READ,
    RX,
    EMPTY,
    LOST,
    SERVICE_ERROR
};
typedef struct {
    enum op op;
    uint8_t address, local;
    uint32_t deadline, extra_us;
    micu_frame_t frame;
    bool fail;
    bool provider_failed;
    micu_open_t open_result;
} event_t;
/* The largest single-tag case has 74 child reads, each with TX and RX,
 * after the shared gateway search, identification and both roster pages. */
static event_t events[180];
static size_t used, cursor;
static micu_result_t result;
static micu_family_t family;

void td_setup(void) {
    used = cursor = 0;
    family = MICU_CLASSIC;
    memset(&result, 0xa5, sizeof result);
}

static event_t *add(enum op op) {
    TEST_ASSERT(used < sizeof events / sizeof events[0]);
    events[used] = (event_t){.op = op};
    return &events[used++];
}

static event_t *take(enum op op) {
    TEST_ASSERT(cursor < used);
    event_t *e = &events[cursor++];
    TEST_ASSERT_EQUAL_INT(op, e->op);
    return e;
}

static micu_open_t open_bus(void *ctx, micu_family_t profile) {
    TEST_ASSERT_EQUAL_INT(family, profile);
    event_t *e = take(OPEN);
    if (e->fail)
        return MICU_OPEN_ERROR;
    return e->open_result ? e->open_result : MICU_OPENED;
}

static bool reset_bus(void *ctx) { return !take(RESET)->fail; }

static micu_status_t close_bus(void *ctx) {
    TEST_ASSERT_EQUAL_INT(0, result.gateway);
    return take(CLOSE)->fail ? MICU_CLOSE_FAILED : MICU_OK;
}

static micu_tx_t outcome(const event_t *e) {
    if (e->fail)
        return MICU_TX_ERROR;
    return e->provider_failed ? MICU_PROVIDER_FAILED : MICU_SENT;
}

static micu_tx_t slow(void *ctx, uint8_t address, uint8_t keys[2]) {
    TEST_ASSERT_EQUAL_INT(0x46, address);
    keys[0] = 0xda;
    keys[1] = 0x8f;
    return outcome(take(SLOW));
}

static micu_tx_t send(void *ctx, bool fast, const uint8_t *p, size_t n) {
    if (fast || n == 5) {
        const uint8_t start[] = {0x81, 0x46, 0xf0, 0x81, 0x38};
        TEST_ASSERT_EQUAL_INT(sizeof start, n);
        TEST_ASSERT_EQUAL_MEM(start, p, n);
        return outcome(take(fast ? FAST : START));
    }
    event_t *e = take(READ);
    const uint8_t read[] = {
        0x80, e->address, 0xf0, 3,
        0x21, e->local,   1,    (uint8_t)(0x95 + e->address + e->local)};
    TEST_ASSERT_EQUAL_INT(sizeof read, n);
    TEST_ASSERT_EQUAL_MEM(read, p, n);
    return outcome(e);
}

static micu_rx_t receive(void *ctx, uint32_t deadline, micu_frame_t *frame) {
    TEST_ASSERT(cursor < used);
    event_t *e = &events[cursor++];
    TEST_ASSERT_EQUAL_INT(e->deadline * 1000u + e->extra_us, deadline);
    *frame = e->frame;
    if (e->op == EMPTY)
        return MICU_RX_SETTLED_EMPTY;
    if (e->op == LOST)
        return MICU_RX_ERROR;
    if (e->op == SERVICE_ERROR)
        return MICU_RX_SERVICE_FAILED;
    TEST_ASSERT_EQUAL_INT(RX, e->op);
    return MICU_RX_FRAME;
}

static void run(uint8_t links, micu_status_t expected) {
    const micu_io_t io = {.open = open_bus,
                          .close = close_bus,
                          .send = send,
                          .receive = receive,
                          .five_baud = slow,
                          .reset = reset_bus};
    TEST_ASSERT_EQUAL_INT(expected, micu_discover(family, links, &io, &result));
    TEST_ASSERT_EQUAL_INT(used, cursor);
    if (expected != MICU_OK) {
        TEST_ASSERT_EQUAL_INT(0, result.gateway);
        TEST_ASSERT_EQUAL_INT(0, result.identity_count);
        TEST_ASSERT_FALSE(result.roster_complete);
    }
}

static micu_frame_t *packet(uint8_t src, unsigned deadline, const uint8_t *p,
                            size_t n) {
    event_t *e = add(RX);
    e->deadline = deadline;
    micu_frame_t *f = &e->frame;
    f->elapsed_us = 12000;
    f->len = n + 4;
    f->bytes[0] = 0x80 + n;
    f->bytes[1] = 0xf0;
    f->bytes[2] = src;
    memcpy(f->bytes + 3, p, n);
    for (size_t i = 0; i < n + 3; ++i)
        f->bytes[n + 3] += f->bytes[i];
    return f;
}

#define REPLY(src, deadline, ...)                                              \
    packet(src, deadline, (uint8_t[]){__VA_ARGS__},                            \
           sizeof((uint8_t[]){__VA_ARGS__}))

static void start(void) {
    add(OPEN);
    add(FAST);
    if (family == MICU_CLASSIC)
        REPLY(0x46, 650, 0xc1);
    else
        REPLY(0x46, 650, 0xc1, 0xda, 0x8f);
}

static unsigned request(uint8_t a, uint8_t local) {
    event_t *e = add(READ);
    e->address = a;
    e->local = local;
    return family == MICU_CLASSIC ? 1100 : local == 0x14 ? 1500 : 2000;
}

static void positive(uint8_t a, uint8_t local, uint8_t first) {
    unsigned window = request(a, local);
    REPLY(a, window, 0x61, local, first, 0, 0, 0, 0, 0);
}

static void negative(uint8_t a, uint8_t local) {
    unsigned window = request(a, local);
    REPLY(a, window, 0x7f, 0x21, 0x31);
}

static void classic_pages(uint8_t a) {
    positive(a, 1, 0x35);
    request(a, 2);
    REPLY(a, 1100, 0x61, 2, 0x30, 0x11, 0x13, 0x30, 0, 0);
    for (unsigned i = 3; i <= 7; ++i)
        positive(a, i, 0);
    positive(a, 0x14, a);
    if (a != 0x13)
        positive(0x13, 0x14, 1);
    positive(0x11, 0x14, 2);
    positive(0x30, 0x14, 3);
    add(CLOSE);
}

TEST(classic_order_and_retained_slow_variant) {
    const uint8_t order[] = {0x13, 0x18, 0x17, 0x10};
    for (unsigned selected = 0; selected <= 4; ++selected) {
        td_setup();
        for (unsigned i = 0; i < 4; ++i) {
            start();
            request(order[i], 0);
            if (i == selected) {
                REPLY(order[i], 1100, 0x61, 0, 1);
                break;
            }
            REPLY(order[i], 1100, 0x61, 0);
            add(i == 3 ? SLOW : CLOSE);
        }
        uint8_t a = order[selected == 4 ? 3 : selected];
        classic_pages(a);
        run(0, MICU_OK);
        TEST_ASSERT_EQUAL_INT(a, result.gateway);
        TEST_ASSERT_EQUAL_INT(selected == 4, result.slow);
        TEST_ASSERT_EQUAL_INT(36, result.tag_count);
        TEST_ASSERT_EQUAL_INT(a == 0x13 ? 3 : 4, result.identity_count);
        TEST_ASSERT_TRUE(result.roster_complete);
    }
}

static bool completed_ioctl(void *ctx, unsigned op, const uint8_t *input,
                            size_t len, micu_ioctl_result_t *reply) {
    static const uint8_t fast[] = {0x81, 0x46, 0xf0, 0x81, 0x38};
    TEST_ASSERT(op == 4 || op == 5);
    TEST_ASSERT_EQUAL_INT(op == 5 ? sizeof fast : 1, len);
    TEST_ASSERT_EQUAL_MEM(op == 5 ? fast : fast + 1, input, len);
    event_t *e = take(op == 5 ? FAST : SLOW);
    reply->api = e->address;
    reply->data = e->frame.bytes;
    reply->len = e->frame.len;
    return !e->fail;
}

TEST(classic_completed_ioctl_checks_sum_and_maps_the_retained_slow_call) {
    const micu_io_t io = {.open = open_bus,
                          .close = close_bus,
                          .send = send,
                          .receive = receive,
                          .classic_ioctl = completed_ioctl};
    for (unsigned i = 0; i < 3; ++i)
        add(OPEN)->open_result = MICU_OPEN_EMPTY;
    add(OPEN);
    add(FAST)->address = 7; /* API error. */
    add(FAST);              /* Completed, empty output. */
    add(FAST)->frame = (micu_frame_t){.len = 2, .bytes = {1, 2}};
    add(FAST)->frame = (micu_frame_t){.len = 2, .bytes = {1, 1}};
    negative(0x10, 0);
    add(SLOW)->address = 1;
    add(SLOW)->address = 0x7f; /* Native default success, no keys required. */
    classic_pages(0x10);
    TEST_ASSERT_EQUAL_INT(MICU_OK,
                          micu_discover(MICU_CLASSIC, 0, &io, &result));
    TEST_ASSERT_EQUAL_INT(used, cursor);
    TEST_ASSERT_TRUE(result.slow);

    td_setup();
    add(OPEN);
    add(FAST)->fail = true;
    add(CLOSE);
    TEST_ASSERT_EQUAL_INT(MICU_IO_ERROR,
                          micu_discover(MICU_CLASSIC, 0, &io, &result));
    TEST_ASSERT_EQUAL_INT(used, cursor);
}

TEST(mode_two_api_status_depends_on_flag_and_operation) {
    micu_wake_status_t s;
    micu_ioctl_result_t r = {.api = 0x0e};
    TEST_ASSERT_TRUE(micu_classic_wake_status(true, &r, &s));
    TEST_ASSERT_EQUAL_INT(0x2e, s.raw);
    TEST_ASSERT_EQUAL_INT(11, s.status);
    r.mode_flag = true;
    TEST_ASSERT_TRUE(micu_classic_wake_status(true, &r, &s));
    TEST_ASSERT_EQUAL_INT(0x34, s.raw);
    TEST_ASSERT_EQUAL_INT(3, s.status);
    r.api = 0x16;
    TEST_ASSERT_TRUE(micu_classic_wake_status(true, &r, &s));
    TEST_ASSERT_EQUAL_INT(0x27, s.raw);
    r.api = 0x100;
    TEST_ASSERT_TRUE(micu_classic_wake_status(true, &r, &s));
    TEST_ASSERT_EQUAL_INT(12, s.status);
    r.api = -1;
    TEST_ASSERT_TRUE(micu_classic_wake_status(true, &r, &s));
    TEST_ASSERT_TRUE(s.default_success);
    TEST_ASSERT_TRUE(micu_classic_wake_status(false, &r, &s));
    TEST_ASSERT_FALSE(s.default_success);
    TEST_ASSERT_EQUAL_INT(0x27, s.raw);
    r.api = 0;
    TEST_ASSERT_FALSE(micu_classic_wake_status(false, &r, &s));
    r.data = (const uint8_t *)"abc";
    r.len = 3;
    TEST_ASSERT_FALSE(micu_classic_wake_status(true, &r, &s));
}

TEST(classic_probe_accepts_a_full_frame_but_roster_pages_stop_at_six_bytes) {
    start();
    const uint8_t probe[28] = {0x61, 0, 1};
    packet(0x13, request(0x13, 0), probe, sizeof probe);
    classic_pages(0x13);
    run(0, MICU_OK);

    td_setup();
    start();
    positive(0x13, 0, 1);
    request(0x13, 1);
    REPLY(0x13, 1100, 0x61, 1, 1, 2, 3, 4, 5, 6, 7);
    add(CLOSE);
    run(0, MICU_BAD_ROSTER);
}

TEST(classic_open_resets_once_and_empty_final_handle_cannot_go_slow) {
    add(OPEN)->open_result = MICU_OPEN_RESET;
    add(RESET);
    add(OPEN)->open_result = MICU_OPEN_RESET;
    for (int i = 0; i < 3; ++i)
        add(OPEN)->open_result = MICU_OPEN_EMPTY;
    run(0, MICU_NO_GATEWAY);
    td_setup();
    add(OPEN)->open_result = MICU_OPEN_RESET;
    add(RESET);
    start();
    positive(0x13, 0, 0);
    classic_pages(0x13);
    run(0, MICU_OK);
}

TEST(classic_completed_wake_failures_reuse_the_channel_six_times) {
    for (unsigned attempts = 1; attempts <= 6; ++attempts) {
        td_setup();
        add(OPEN);
        for (unsigned i = 0; i < attempts; ++i)
            add(FAST)->provider_failed = true;
        uint8_t gateway = 0x13;
        if (attempts == 6) {
            add(CLOSE);
            start();
            gateway = 0x18;
        } else {
            add(FAST);
            REPLY(0x46, 650, 0xc1);
        }
        positive(gateway, 0, 1);
        classic_pages(gateway);
        run(0, MICU_OK);
        TEST_ASSERT_EQUAL_INT(gateway, result.gateway);
    }
}

TEST(classic_exhausted_fast_10_skips_probe_and_retries_only_retained_slow) {
    for (int exhausted = 0; exhausted < 2; ++exhausted) {
        td_setup();
        for (int i = 0; i < 3; ++i)
            add(OPEN)->open_result = MICU_OPEN_EMPTY;
        add(OPEN);
        for (int i = 0; i < 6; ++i)
            add(FAST)->provider_failed = true;
        for (int i = 0; i < 5; ++i)
            add(SLOW)->provider_failed = true;
        add(SLOW)->provider_failed = exhausted;
        if (exhausted)
            add(CLOSE);
        else
            classic_pages(0x10);
        run(0, exhausted ? MICU_NO_GATEWAY : MICU_OK);
        TEST_ASSERT_EQUAL_INT(!exhausted, result.slow);
    }
}

TEST(classic_bad_local_echo_is_a_completed_miss_only_on_a_matched_route) {
    for (int i = 0; i < 4; ++i) {
        td_setup();
        start();
        request(0x13, 0);
        if (!i)
            REPLY(0x13, 1100, 0x61);
        else
            REPLY(i == 2 ? 0x18 : 0x13, 1100, i == 3 ? 0x62 : 0x61, 1, 2);
        add(CLOSE);
        if (i < 2) {
            start();
            positive(0x18, 0, 1);
            classic_pages(0x18);
        }
        run(0, i < 2 ? MICU_OK : MICU_BAD_FRAME);
    }
}

static void service_error(uint8_t address, uint8_t local) {
    unsigned deadline = request(address, local);
    add(SERVICE_ERROR)->deadline = deadline;
}

TEST(counted_completed_service_errors_follow_the_operation) {
    family = MICU_COUNTED;
    start();
    service_error(0x10, 0);
    positive(0x18, 0, 1);
    service_error(0x18, 0x14);
    add(CLOSE);
    add(OPEN);
    add(SLOW);
    add(START);
    REPLY(0x46, 1500, 0xc1, 0xda, 0x8f);
    positive(0x10, 0x14, 1);
    service_error(0x10, 0x14);
    positive(0x10, 1, 0);
    add(CLOSE);
    run(43, MICU_OK);
    TEST_ASSERT_TRUE(result.slow);
    TEST_ASSERT_FALSE(result.identities[0].has_vid);
    micu_lookup_t lookup;
    TEST_ASSERT_EQUAL_INT(MICU_VID_EXCEPTION,
                          micu_lookup(family, result.identities, &lookup));
    TEST_ASSERT_EQUAL_INT(0, lookup.code);
}

TEST(counted_slow_retries_only_completed_write_failures_up_to_three_calls) {
    for (int i = 0; i < 3; ++i) {
        td_setup();
        family = MICU_COUNTED;
        add(OPEN);
        add(FAST)->provider_failed = !i;
        if (i) {
            add(SERVICE_ERROR)->deadline = 650;
            add(CLOSE);
            add(OPEN);
            add(SLOW);
            add(START)->provider_failed = true;
            add(START)->provider_failed = true;
            add(START)->provider_failed = i == 1;
            if (i == 2) {
                REPLY(0x46, 1500, 0xc1, 0xda, 0x8f);
                positive(0x10, 0x14, 0x42);
                negative(0x10, 0x14);
                positive(0x10, 1, 0);
            }
        }
        add(CLOSE);
        run(43, i == 2 ? MICU_OK : MICU_IO_ERROR);
    }
}

TEST(classic_pending_rewrites_without_spending_either_retry) {
    start();
    request(0x13, 0);
    event_t *e = add(EMPTY);
    e->deadline = 1100;
    e->frame.elapsed_us = 1100000;
    request(0x13, 0);
    REPLY(0x13, 1100, 0x7f, 0x21, 0x19);
    for (int i = 0; i < 8; ++i) {
        request(0x13, 0);
        REPLY(0x13, 1100, 0x7f, 0x21, 0x78);
    }
    positive(0x13, 0, 1);
    classic_pages(0x13);
    run(0, MICU_OK);
}

TEST(classic_exhaustion_needs_three_worker_confirmed_empty_reads) {
    start();
    for (int i = 0; i < 3; ++i) {
        request(0x13, 0);
        event_t *e = add(EMPTY);
        e->deadline = 1100;
        e->frame.elapsed_us = 1100000;
    }
    add(CLOSE);
    start();
    positive(0x18, 0, 1);
    classic_pages(0x18);
    run(0, MICU_OK);
}

static void counted_ids(uint8_t address) {
    positive(address, 0x14, address);
    positive(address, 0x14, address);
}

TEST(counted_shares_wake_and_preserves_duplicate_occurrences) {
    family = MICU_COUNTED;
    start();
    negative(0x10, 0);
    positive(0x18, 0, 1);
    counted_ids(0x18);
    positive(0x18, 1, 4);
    request(0x18, 2);
    REPLY(0x18, 2000, 0x61, 2, 0x30, 0x35, 0x30, 0x11, 0x12, 0);
    counted_ids(0x30);
    positive(0x35, 0x14, 1);
    positive(0x30, 0x14, 2);
    negative(0x30, 0x14);
    negative(0x11, 0x14);
    add(CLOSE);
    run(43, MICU_OK);
    TEST_ASSERT_EQUAL_INT(0x18, result.gateway);
    TEST_ASSERT_EQUAL_INT(4, result.tag_count);
    TEST_ASSERT_EQUAL_INT(3, result.identity_count);
    TEST_ASSERT_EQUAL_INT(0x30, result.identities[1].id[0]);
    TEST_ASSERT_TRUE(result.identity_conflict);
}

TEST(counted_duplicate_can_supply_a_missing_primary_then_a_variant) {
    family = MICU_COUNTED;
    start();
    positive(0x10, 0, 1);
    counted_ids(0x10);
    positive(0x10, 1, 4);
    request(0x10, 2);
    REPLY(0x10, 2000, 0x61, 2, 0x11, 0x35, 0x11, 0x11, 0x30, 0x30);
    negative(0x11, 0x14);
    positive(0x35, 0x14, 1);
    positive(0x11, 0x14, 2);
    negative(0x11, 0x14);
    positive(0x11, 0x14, 2);
    positive(0x11, 0x14, 3);
    add(CLOSE);
    run(43, MICU_OK);
    TEST_ASSERT_EQUAL_INT(3, result.identity_count);
    TEST_ASSERT_EQUAL_INT(0x35, result.identities[1].address);
    TEST_ASSERT_EQUAL_INT(0x11, result.identities[2].address);
    TEST_ASSERT_EQUAL_INT(2, result.identities[2].id[0]);
    TEST_ASSERT_TRUE(result.identities[2].has_vid);
    TEST_ASSERT_EQUAL_INT(3, result.identities[2].vid[0]);
    TEST_ASSERT_FALSE(result.identity_conflict);
    TEST_ASSERT_EQUAL_INT(0, result.tags[4]);
}

TEST(counted_recovery_reopens_once_and_skips_local_zero) {
    for (int i = 0; i < 3; ++i) {
        td_setup();
        family = MICU_COUNTED;
        if (!i) {
            add(OPEN);
            add(FAST);
            REPLY(0x46, 650, 0x7f, 0x81, 0x11);
        } else {
            start();
            if (i == 2)
                negative(0x10, 0);
            uint8_t a = i == 1 ? 0x10 : 0x18;
            positive(a, 0, 1);
            negative(a, 0x14);
        }
        add(CLOSE);
        add(OPEN);
        add(SLOW);
        add(START);
        REPLY(0x46, 1500, 0xc1, 0xda, 0x8f);
        positive(0x10, 0x14, 1);
        negative(0x10, 0x14);
        positive(0x10, 1, 0);
        add(CLOSE);
        run(44, MICU_OK);
        TEST_ASSERT_TRUE(result.slow && result.roster_complete);
    }
}

TEST(counted_pending_extends_the_original_read_before_matching_service) {
    family = MICU_COUNTED;
    add(OPEN);
    add(FAST);
    REPLY(0x46, 650, 0x7f, 0x21, 0x78)->elapsed_us = 649000;
    REPLY(0x46, 5649, 0xc1, 0xda, 0x8f)->elapsed_us = 1000000;
    request(0x10, 0);
    micu_frame_t *pending = REPLY(0x10, 2000, 0x7f, 0x81, 0x78);
    pending->elapsed_us = 900000;
    pending->previous_poll_us = 899755;
    REPLY(0x10, 5899, 0x7f, 0x21, 0x31)->elapsed_us = 5899699;
    events[used - 1].extra_us = 700;
    negative(0x18, 0);
    add(CLOSE);
    run(0, MICU_NO_GATEWAY);
}

TEST(counted_pending_charges_the_poll_that_delivered_it) {
    for (int expired = 0; expired < 2; ++expired) {
        td_setup();
        family = MICU_COUNTED;
        start();
        request(0x10, 0);
        /* At TX + 700 us the scheduler has 49,993 ticks left. The
         * boundary pass can consume a final before charging itself. */
        REPLY(0x10, 2000, 0x7f, 0x21, 0x78)->elapsed_us = 700;
        micu_frame_t *final = REPLY(0x10, 5000, 0x7f, 0x21, 0x31);
        final->previous_poll_us = expired ? 5000000 : 700;
        final->elapsed_us = 5000000 + expired;
        if (!expired)
            negative(0x18, 0);
        add(CLOSE);
        run(0, expired ? MICU_IO_ERROR : MICU_NO_GATEWAY);
    }
}

TEST(invalid_or_ambiguous_replies_cannot_advance_the_search) {
    for (int i = 0; i < 9; ++i) {
        td_setup();
        family = MICU_COUNTED;
        start();
        request(0x10, 0);
        if (i == 0)
            add(LOST)->deadline = 2000;
        else if (i == 1)
            add(EMPTY)->deadline = 2000;
        else if (i == 2)
            REPLY(0x10, 2000, 0x7f, 0x21, 0x31)->previous_poll_us = 2000000;
        else if (i == 3)
            REPLY(0x18, 2000, 0x7f, 0x21, 0x31);
        else if (i == 4)
            REPLY(0x10, 2000, 0x7f, 0x81, 0x31);
        else if (i == 5)
            REPLY(0x10, 2000, 0x61, 0, 1);
        else if (i == 6)
            REPLY(0x10, 2000, 0x7f, 0x21, 0x31)->bytes[6] ^= 1;
        else if (i == 7)
            REPLY(0x10, 2000, 0x61, 1, 0, 0, 0, 0, 0, 0);
        else
            REPLY(0x10, 2000, 0x7f, 0x21, 0x31)->len = 33;
        add(CLOSE);
        run(0, i <= 2 ? MICU_IO_ERROR : MICU_BAD_FRAME);
    }
}

TEST(failed_close_never_publishes_an_inventory_or_authorizes_recovery) {
    family = MICU_COUNTED;
    start();
    positive(0x10, 0, 1);
    counted_ids(0x10);
    positive(0x10, 1, 0);
    add(CLOSE)->fail = true;
    run(0, MICU_CLOSE_FAILED);
    td_setup();
    family = MICU_COUNTED;
    add(OPEN);
    add(FAST);
    REPLY(0x46, 650, 0x7f, 0x81, 0x11);
    add(CLOSE)->fail = true;
    run(43, MICU_CLOSE_FAILED);
}

TEST(invalid_profiles_do_not_claim_a_bus) {
    run(43, MICU_INVALID);
    family = MICU_COUNTED;
    run(42, MICU_INVALID);
    run(46, MICU_INVALID);
    family = 0;
    run(0, MICU_INVALID);
}

TEST(counted_project_width_controls_child_reads_before_any_probe) {
    const uint8_t widths[] = {0, 43, 44, 45};
    for (size_t i = 0; i < sizeof widths; ++i) {
        td_setup();
        family = MICU_COUNTED;
        start();
        positive(0x10, 0, 1);
        counted_ids(0x10);
        positive(0x10, 1, 3);
        request(0x10, 2);
        REPLY(0x10, 2000, 0x61, 2, 0x11, 0x60, 0x2f, 0, 0, 0);
        if (widths[i])
            counted_ids(0x11);
        if (widths[i] >= 44)
            positive(0x60, 0x14, 1);
        if (widths[i] == 45)
            counted_ids(0x2f);
        add(CLOSE);
        run(widths[i], i ? MICU_OK : MICU_BAD_ROSTER);
        if (i)
            TEST_ASSERT_EQUAL_INT(i + 1, result.identity_count);
    }
}

TEST(bcm_prefix_expands_in_project_order_with_primary_and_variant_reads) {
    /* D3Index order for the 45-link project. Each row ends with the
     * number of identification subservices in the composite. */
    static const uint8_t links[][2] = {
        {0x11, 2}, {0x12, 2}, {0x2f, 2}, {0x30, 2}, {0x31, 2}, {0x32, 2},
        {0x33, 2}, {0x34, 2}, {0x35, 1}, {0x39, 2}, {0x3b, 2}, {0x3f, 2},
        {0x51, 2}, {0x57, 1}, {0x60, 1}, {0x71, 1}, {0x72, 2}, {0x73, 1},
        {0x74, 2}, {0x75, 2}, {0x76, 2}, {0x77, 2}, {0x78, 2}, {0x7a, 2},
        {0x7b, 2}, {0x7d, 2}, {0x7e, 2}, {0x7f, 1}, {0x90, 1}, {0x91, 2},
        {0x94, 1}, {0x95, 2}, {0x96, 1}, {0x9a, 2}, {0x9c, 1}, {0x9f, 1},
        {0xa2, 2}, {0xa3, 1}, {0xa7, 1}, {0xac, 2}, {0xae, 2}, {0xaf, 1},
        {0xb6, 1}, {0xb8, 2}, {0xc0, 1}};
    family = MICU_COUNTED;
    start();
    negative(0x10, 0);
    positive(0x18, 0, 1);
    counted_ids(0x18);
    positive(0x18, 1, 1);
    positive(0x18, 2, 0xbc);
    for (size_t i = 0; i < sizeof links / sizeof links[0]; ++i)
        for (int j = 0; j < links[i][1]; ++j)
            positive(links[i][0], 0x14, links[i][0]);
    add(CLOSE);
    run(45, MICU_OK);
    TEST_ASSERT_EQUAL_INT(46, result.identity_count);
    TEST_ASSERT_EQUAL_INT(0xc0, result.identities[45].address);
}

TEST(failed_wake_or_uncertain_write_never_starts_another_profile) {
    for (int i = 0; i < 5; ++i) {
        td_setup();
        family = i ? MICU_COUNTED : MICU_CLASSIC;
        add(OPEN);
        add(FAST);
        if (i == 0) {
            REPLY(0x46, 650, 0x7f, 0x81, 0x78);
        } else if (i == 1) {
            REPLY(0x46, 650, 0xc1);
        } else if (i == 2) {
            REPLY(0x46, 650, 0xc1, 0xda, 0x8f);
            request(0x10, 0);
            events[used - 1].fail = true;
        } else {
            REPLY(0x46, 650, 0x7f, 0x81, 0x11);
            add(CLOSE);
            add(OPEN);
            add(SLOW)->fail = i == 3;
            if (i == 4) {
                add(START);
                REPLY(0x46, 1500, 0x7f, 0x81, 0x11);
            }
        }
        add(CLOSE);
        run(0, i < 2 ? MICU_BAD_FRAME : i == 4 ? MICU_REJECTED : MICU_IO_ERROR);
    }
}

TEST(counted_requires_the_entire_list_and_only_one_tag_from_page_seven) {
    for (int i = 0; i < 3; ++i) {
        td_setup();
        family = MICU_COUNTED;
        start();
        positive(0x10, 0, 1);
        counted_ids(0x10);
        positive(0x10, 1, i == 1 ? 32 : 31);
        positive(0x10, 2, 0x11);
        if (i == 2) {
            negative(0x10, 3);
        } else {
            for (int page = 3; page <= 6; ++page)
                positive(0x10, page, 0);
            request(0x10, 7);
            REPLY(0x10, 2000, 0x61, 7, 0x35, 0x30, 0, 0, 0, 0);
        }
        if (!i) {
            counted_ids(0x11);
            positive(0x35, 0x14, 1);
        }
        add(CLOSE);
        run(43, MICU_OK);
        TEST_ASSERT_EQUAL_INT(!i, result.roster_complete);
        TEST_ASSERT_EQUAL_INT(i ? 0 : 31, result.tag_count);
        for (size_t j = result.tag_count; j < sizeof result.tags; ++j)
            TEST_ASSERT_EQUAL_INT(0, result.tags[j]);
    }
}

TEST(extended_header_and_short_classic_pages_keep_their_slot_offsets) {
    start();
    positive(0x13, 0, 1);
    negative(0x13, 1);
    request(0x13, 2);
    micu_frame_t *f = REPLY(0x13, 1100, 0x61, 2, 0x35);
    *f = (micu_frame_t){.elapsed_us = 11000,
                        .len = 8,
                        .bytes = {0x80, 0xf0, 0x13, 3, 0x61, 2, 0x35, 0x1e}};
    positive(0x13, 3, 0x11);
    for (int p = 4; p <= 7; ++p)
        positive(0x13, p, 0);
    positive(0x13, 0x14, 1);
    negative(0x11, 0x14);
    positive(0x35, 0x14, 2);
    add(CLOSE);
    run(0, MICU_OK);
    TEST_ASSERT_FALSE(result.roster_complete);
    TEST_ASSERT_EQUAL_INT(0x35, result.tags[0]);
    TEST_ASSERT_EQUAL_INT(0, result.tags[1]);
    TEST_ASSERT_EQUAL_INT(0x11, result.tags[6]);
    TEST_ASSERT_EQUAL_INT(3, result.identity_count);
    TEST_ASSERT_TRUE(result.identities[1].configured);
    TEST_ASSERT_FALSE(result.identities[1].has_config);
    TEST_ASSERT_EQUAL_INT(0x35, result.identities[2].address);
    TEST_ASSERT_FALSE(result.identities[2].configured);
}

static void run_profile(const micu_classic_profile_t *profile,
                        micu_status_t expected) {
    const micu_io_t io = {.open = open_bus,
                          .close = close_bus,
                          .send = send,
                          .receive = receive,
                          .five_baud = slow};
    TEST_ASSERT_EQUAL_INT(expected,
                          micu_discover_classic(profile, &io, &result));
    TEST_ASSERT_EQUAL_INT(used, cursor);
}

static void classic_identity_pages(void) {
    start();
    negative(0x13, 0);
    add(CLOSE);
    start();
    positive(0x18, 0, 1);
    negative(0x18, 1);
    request(0x18, 2);
    REPLY(0x18, 1100, 0x61, 2, 0x72, 0x30, 0x11, 0x13, 0x14, 0x13);
    for (int p = 3; p <= 7; ++p)
        positive(0x18, p, 0);
}

TEST(classic_gateway_fallback_skips_child_reads_even_without_vehicle_data) {
    const micu_classic_profile_t profile = {.year = 2010,
                                            .model = "ACCORD_HYBRID"};
    const uint8_t key[] = {0x0a, 0, 0, 0x4c, 0, 0};
    const uint8_t roles[] = {0x18, 0x13, 0x14, 0x11, 0x30, 0x72};
    for (int known = 0; known < 2; ++known) {
        td_setup();
        classic_identity_pages();
        negative(0x18, 0x14);
        add(CLOSE);
        if (known)
            run_profile(&profile, MICU_OK);
        else
            run(0, MICU_OK);
        TEST_ASSERT_TRUE(result.roster_complete);
        TEST_ASSERT_EQUAL_INT(sizeof roles, result.identity_count);
        for (size_t i = 0; i < sizeof roles; ++i) {
            const micu_identity_t *id = &result.identities[i];
            TEST_ASSERT_EQUAL_INT(roles[i], id->address);
            TEST_ASSERT_TRUE(id->configured);
            TEST_ASSERT_EQUAL_INT(known, id->has_config);
            TEST_ASSERT_FALSE(id->blank);
            TEST_ASSERT_EQUAL_INT(0, id->observed_len);
            if (known)
                TEST_ASSERT_EQUAL_MEM(key, id->id, sizeof key);
        }
    }
}

TEST(classic_short_ids_use_fresh_buffers_and_removed_roles_are_skipped) {
    const micu_classic_profile_t profile = {
        .driver_removed = true, .assistant_removed = true, .alt_removed = true};
    classic_identity_pages();
    request(0x18, 0x14);
    REPLY(0x18, 1100, 0x61, 0x14, 1, 2, 3, 4, 5);
    request(0x11, 0x14);
    REPLY(0x11, 1100, 0x61, 0x14, 6);
    positive(0x30, 0x14, 0);
    add(CLOSE);
    run_profile(&profile, MICU_OK);
    const uint8_t gateway[] = {1, 2, 3, 4, 5, 0};
    const uint8_t child[] = {6, 0, 0, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(3, result.identity_count);
    TEST_ASSERT_EQUAL_INT(5, result.identities[0].observed_len);
    TEST_ASSERT_EQUAL_MEM(gateway, result.identities[0].id, sizeof gateway);
    TEST_ASSERT_EQUAL_INT(1, result.identities[1].observed_len);
    TEST_ASSERT_EQUAL_MEM(child, result.identities[1].id, sizeof child);
    TEST_ASSERT_TRUE(result.identities[2].blank);
    TEST_ASSERT_FALSE(result.identities[2].configured);
    TEST_ASSERT_EQUAL_INT(0x72, result.tags[0]);
}

TEST(classic_blank_detection_uses_only_observed_bytes) {
    start();
    positive(0x13, 0, 1);
    positive(0x13, 1, 0);
    positive(0x13, 2, 0x11);
    for (uint8_t page = 3; page <= 7; ++page)
        positive(0x13, page, 0);
    request(0x13, 0x14);
    REPLY(0x13, 1100, 0x61, 0x14, 0xff);
    request(0x11, 0x14);
    REPLY(0x11, 1100, 0x61, 0x14, 0xff, 0xff, 0);
    add(CLOSE);
    run(0, MICU_OK);
    TEST_ASSERT_TRUE(result.identities[0].blank);
    TEST_ASSERT_FALSE(result.identities[1].blank);
}

TEST(classic_incomplete_or_unmapped_profile_is_rejected_before_open) {
    const micu_classic_profile_t invalid[] = {
        {.year = 2008},
        {.model = "ACCORD"},
        {.year = 2002, .model = "ACCORD"},
        {.year = 2011, .model = "ACCORD"},
        {.year = 2010, .model = "ACCORD_HYBRID_X"},
        {.year = 2008, .model = "UNKNOWN"},
    };
    for (size_t i = 0; i < sizeof invalid / sizeof invalid[0]; ++i)
        run_profile(&invalid[i], MICU_INVALID);
}

TEST(counted_blank_primaries_and_distinct_variant_reads_preserve_discovery) {
    family = MICU_COUNTED;
    start();
    positive(0x10, 0, 1);
    positive(0x10, 0x14, 0);
    positive(0x10, 0x14, 0x48);
    positive(0x10, 1, 3);
    request(0x10, 2);
    REPLY(0x10, 2000, 0x61, 2, 0x30, 0x11, 0x11, 0, 0, 0);
    request(0x30, 0x14);
    REPLY(0x30, 1500, 0x61, 0x14, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff);
    negative(0x30, 0x14);
    positive(0x11, 0x14, 0x12);
    negative(0x11, 0x14);
    positive(0x11, 0x14, 0x12);
    positive(0x11, 0x14, 0x34);
    add(CLOSE);
    run(43, MICU_OK);
    TEST_ASSERT_TRUE(result.roster_complete);
    TEST_ASSERT_FALSE(result.identity_conflict);
    TEST_ASSERT_EQUAL_INT(3, result.identity_count);
    TEST_ASSERT_TRUE(result.identities[0].blank);
    TEST_ASSERT_EQUAL_INT(6, result.identities[0].observed_len);
    TEST_ASSERT_EQUAL_INT(0, result.identities[0].id[0]);
    TEST_ASSERT_TRUE(result.identities[0].has_vid);
    TEST_ASSERT_EQUAL_INT(0x48, result.identities[0].vid[0]);
    TEST_ASSERT_TRUE(result.identities[1].blank);
    TEST_ASSERT_FALSE(result.identities[1].has_vid);
    TEST_ASSERT_FALSE(result.identities[2].blank);
    TEST_ASSERT_EQUAL_INT(0x12, result.identities[2].id[0]);
    TEST_ASSERT_TRUE(result.identities[2].has_vid);
    TEST_ASSERT_EQUAL_INT(0x34, result.identities[2].vid[0]);
}

TEST(classic_child_underflow_uses_configuration_only_for_that_role) {
    const micu_classic_profile_t profile = {.year = 2003, .model = "ACCORD"};
    const uint8_t key[] = {3, 0, 0, 1, 0, 0};
    classic_identity_pages();
    positive(0x18, 0x14, 1);
    request(0x13, 0x14);
    REPLY(0x13, 1100, 0x61, 0x14);
    positive(0x14, 0x14, 2);
    positive(0x11, 0x14, 3);
    positive(0x30, 0x14, 4);
    positive(0x72, 0x14, 5);
    add(CLOSE);
    run_profile(&profile, MICU_OK);
    TEST_ASSERT_EQUAL_INT(6, result.identity_count);
    TEST_ASSERT_TRUE(result.identities[1].configured);
    TEST_ASSERT_TRUE(result.identities[1].has_config);
    TEST_ASSERT_EQUAL_MEM(key, result.identities[1].id, sizeof key);
    TEST_ASSERT_FALSE(result.identities[2].configured);
    TEST_ASSERT_EQUAL_INT(2, result.identities[2].id[0]);
}

TEST(classic_invalid_identity_or_transport_loss_cannot_use_fallback) {
    for (int lost = 0; lost < 2; ++lost) {
        td_setup();
        classic_identity_pages();
        request(0x18, 0x14);
        if (lost)
            add(LOST)->deadline = 1100;
        else
            REPLY(0x18, 1100, 0x61, 0x14, 1, 2, 3, 4, 5, 6, 7);
        add(CLOSE);
        run(0, lost ? MICU_IO_ERROR : MICU_BAD_IDENTITY);
    }
}

TEST(classic_usa_keys_keep_the_wire_id_and_select_by_address) {
    micu_identity_t id = {.address = 0x13,
                          .id = {'0', '8', '0', 'T', 'A', '0'},
                          .observed_len = 6};
    micu_lookup_t match;
    TEST_ASSERT_EQUAL_INT(MICU_CLASSIC_CANDIDATE,
                          micu_lookup(MICU_CLASSIC, &id, &match));
    TEST_ASSERT_EQUAL_MEM("080TA0\x05", match.key, 7);
    TEST_ASSERT_EQUAL_STRING("MICU-001", match.name);
    TEST_ASSERT_EQUAL_INT(12785, match.row);
    id.address = 0x30;
    TEST_ASSERT_EQUAL_INT(MICU_CLASSIC_CANDIDATE,
                          micu_lookup(MICU_CLASSIC, &id, &match));
    TEST_ASSERT_EQUAL_STRING("PW-0014", match.name);
    TEST_ASSERT_EQUAL_INT(12787, match.row);
    TEST_ASSERT_EQUAL_MEM("080TA0", id.id, 6);
    id.address = 0x17;
    TEST_ASSERT_EQUAL_INT(MICU_CLASSIC_UNMAPPED,
                          micu_lookup(MICU_CLASSIC, &id, &match));
    TEST_ASSERT_EQUAL_INT(0, match.row);
    id.configured = true;
    TEST_ASSERT_EQUAL_INT(MICU_PROFILE_REQUIRED,
                          micu_lookup(MICU_CLASSIC, &id, &match));
    TEST_ASSERT_EQUAL_INT(0, match.key[6]);
}

TEST(counted_variant_uses_only_the_secondary_read_on_the_current_base) {
    micu_identity_t id = {
        .address = 0x10, .id = {'1', '4', '0', 'T', '5', 'A'}, .has_vid = true};
    micu_lookup_t match;
    TEST_ASSERT_EQUAL_INT(MICU_NO_VARIANT,
                          micu_lookup(MICU_COUNTED, &id, &match));
    TEST_ASSERT_EQUAL_INT(0xd059, match.code);
    TEST_ASSERT_EQUAL_INT(2000, match.vendor);
    TEST_ASSERT_EQUAL_STRING("", match.name);
    memcpy(id.vid, id.id, 6);
    memset(id.id, 0, 6);
    TEST_ASSERT_EQUAL_INT(MICU_VARIANT_SELECTED,
                          micu_lookup(MICU_COUNTED, &id, &match));
    TEST_ASSERT_EQUAL_STRING("EV_A_313430543541_BV_MICU", match.name);
    id.address = 0x11;
    TEST_ASSERT_EQUAL_INT(MICU_NO_VARIANT,
                          micu_lookup(MICU_COUNTED, &id, &match));
    id.address = 0x35;
    TEST_ASSERT_EQUAL_INT(MICU_PRIMARY_ONLY,
                          micu_lookup(MICU_COUNTED, &id, &match));
    id.address = 0x51;
    memcpy(id.vid, "170\x84\x82\x78", 6);
    TEST_ASSERT_EQUAL_INT(MICU_VARIANT_SELECTED,
                          micu_lookup(MICU_COUNTED, &id, &match));
    TEST_ASSERT_EQUAL_STRING("EV_A_313730848278_BV_AC", match.name);
}
