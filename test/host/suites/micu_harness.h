/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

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
    ACTION,
    DIALOG,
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
    if (n == 13 || n == 6) {
        event_t *e = take(ACTION);
        TEST_ASSERT_EQUAL_INT(e->frame.len, n);
        TEST_ASSERT_EQUAL_MEM(e->frame.bytes, p, n);
        return outcome(e);
    }
    event_t *e = take(READ);
    const uint8_t read[] = {
        0x80, e->address, 0xf0, 3,
        0x21, e->local,   1,    (uint8_t)(0x95 + e->address + e->local)};
    TEST_ASSERT_EQUAL_INT(sizeof read, n);
    TEST_ASSERT_EQUAL_MEM(read, p, n);
    return outcome(e);
}

static micu_rx_t receive(void *ctx, micu_window_t window, uint32_t deadline,
                         micu_frame_t *frame) {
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

static const micu_io_t transcript = {.open = open_bus,
                                     .close = close_bus,
                                     .send = send,
                                     .receive = receive,
                                     .five_baud = slow,
                                     .reset = reset_bus};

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
