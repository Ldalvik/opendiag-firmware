/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "esp_timer.h"
#include "fake_clock.h"
#include "kline_codec.h"
#include "kline_obd.h"
#include "obd_kline.h"
#include "td_test.h"
#include "vif.h"

static const char good[] = "1HGEJ6622TA000001";
enum fault {
    NONE,
    FAST_NEGATIVE,
    FAST_BAD_KEY,
    FAST_BAD_SOURCE,
    FAST_PARTIAL,
    FAST_EXTRA,
    FAST_BOUNDARY,
    FAST_STALE_TX,
    FAST_FUTURE_TX,
    RECORD_PARTIAL,
    RECORD_DUPLICATE,
    RECORD_FOREIGN,
    RECORD_CHECKSUM,
    RECORD_STATUS,
    RECORD_LOSS,
    RECORD_STALE,
    RECORD_FUTURE,
    RECORD_LATE,
    RECORD_EXTRA,
    RECORD_NEGATIVE,
    BAD_VIN,
    TX_FAILED,
    TX_STALLED,
    TX_PENDING,
    CLOSE_FAILED,
    CLOSE_CHANGED,
    OPEN_RETAINED,
    CONFIG_FAILED,
    INIT_FAILED
};
typedef struct {
    uint8_t bytes[25];
    size_t length;
    unsigned delay;
} event_t;
static struct {
    enum fault fault;
    event_t events[8];
    unsigned count, next, due, opens, closes, fasts, slows, sends, barriers;
    unsigned cancel_at, abort_at, init_ms;
    bus_param_t last_param;
    uint32_t last_value, frame_mode, sequence, tx_start, tx_end, last_rx;
    uint8_t kb1, kb2;
    bool held, live, silent_fast, silent_vin, single, long_header, kwp;
    bool scheduled, residual, foreign, cancelled_tx;
} fake;

void td_setup(void) {
    fake_clock_reset();
    memset(&fake, 0, sizeof(fake));
    fake.live = true;
    fake.kb1 = fake.kb2 = 8;
    fake.init_ms = 50;
}
static bool current(uint32_t generation) {
    return fake.live && generation == 7;
}
static bool poll(void *ctx) {
    if (fake.cancel_at && fake_clock_ms() >= fake.cancel_at)
        fake.live = false;
    return fake.live;
}
static const vin_owner_t owner = {
    .generation = 7, .current = current, .poll = poll};
bool vif_shell_abort_pending(void) {
    return fake.abort_at && fake_clock_ms() >= fake.abort_at;
}
vif_bus_t vif_bus_current(vif_owner_t owner, vif_bus_t bus) {
    TEST_ASSERT_EQUAL_INT(VIF_OWNER_SHELL, owner);
    TEST_ASSERT_EQUAL_INT(VIF_BUS_KLINE, bus);
    return fake.held ? VIF_BUS_KLINE : VIF_BUS_NONE;
}
bool vif_bus_is_open(vif_owner_t owner, vif_bus_t bus) {
    return vif_bus_current(owner, bus) == bus;
}
esp_err_t vif_bus_open(vif_owner_t owner, vif_bus_t bus,
                       const vif_bus_cfg_t *cfg) {
    TEST_ASSERT_FALSE(fake.held);
    TEST_ASSERT_NULL(cfg);
    ++fake.opens;
    if (fake.foreign)
        return ESP_ERR_INVALID_STATE;
    fake.held = true;
    fake.sequence = 0;
    fake.count = fake.next = 0;
    fake.scheduled = false;
    return fake.fault == OPEN_RETAINED ? ESP_FAIL : ESP_OK;
}
esp_err_t vif_bus_close(vif_owner_t owner, vif_bus_t bus) {
    TEST_ASSERT_TRUE(fake.held);
    ++fake.closes;
    if (fake.fault == CLOSE_FAILED)
        return ESP_FAIL;
    if (fake.fault == CLOSE_CHANGED)
        fake.live = false;
    fake.held = false;
    return ESP_OK;
}
int vif_bus_param_set(vif_owner_t owner, vif_bus_t bus, bus_param_t key,
                      uint32_t value) {
    TEST_ASSERT_TRUE(fake.held);
    fake.last_param = key;
    fake.last_value = value;
    if (key == BUS_P_KLINE_FRAME_MODE)
        fake.frame_mode = value;
    else
        TEST_ASSERT_EQUAL_INT(key == BUS_P_CHECKSUM_RX ? 1 : 0, value);
    return fake.fault == CONFIG_FAILED ? BUS_ERR_BAD_ARG : 0;
}
int vif_bus_param_get(vif_owner_t owner, vif_bus_t bus, bus_param_t key,
                      uint32_t *out) {
    TEST_ASSERT_EQUAL_INT(fake.last_param, key);
    *out = fake.last_value;
    return 0;
}

static event_t *event(const uint8_t *pdu, size_t length, bool kwp,
                      bool extended) {
    TEST_ASSERT(fake.count < sizeof(fake.events) / sizeof(fake.events[0]));
    event_t *e = &fake.events[fake.count++];
    e->delay = 1;
    e->bytes[0] = kwp ? (extended ? 0x80 : 0x80 | length) : 0x48;
    e->bytes[1] = kwp ? 0xf1 : 0x6b;
    e->bytes[2] = 0x10;
    size_t n = 3;
    if (kwp && extended)
        e->bytes[n++] = length;
    memcpy(e->bytes + n, pdu, length);
    n += length;
    e->bytes[n] = kline_checksum(e->bytes, n);
    e->length = n + 1;
    return e;
}

int vif_bus_ioctl(vif_owner_t owner, vif_bus_t bus, bus_ioctl_t op,
                  const void *in, void *out) {
    TEST_ASSERT_EQUAL_INT(BUS_IOCTL_KLINE_OBD, op);
    TEST_ASSERT(in == out);
    kline_obd_call_t *call = out;
    TEST_ASSERT(call->current(call->generation) && call->poll(call->ctx));
    if (call->operation == KLINE_OBD_RX_EMPTY) {
        ++fake.barriers;
        TEST_ASSERT_EQUAL_INT(fake.sequence, call->sequence);
        if (fake.fault == FAST_BOUNDARY && fake.barriers == 1) {
            event((uint8_t[]){0xc1, 0xe9, 0x8f}, 3, true, false)->delay = 0;
            return BUS_ERR_RX_PENDING;
        }
        return fake.residual ? BUS_ERR_INIT : 0;
    }
    TEST_ASSERT_EQUAL_INT(0, call->sequence);
    bool fast = call->operation == KLINE_OBD_FAST;
    fake.kwp = fast || fake.kb2 == 0x8f;
    if (fast)
        ++fake.fasts;
    else
        ++fake.slows;
    TEST_ASSERT_EQUAL_INT(fast ? BUS_KLINE_FRAME_ISO14230
                               : BUS_KLINE_FRAME_ISO9141,
                          fake.frame_mode);
    fake_clock_advance_ms(fake.init_ms);
    call->tx_end_us = (uint32_t)esp_timer_get_time();
    if (fake.fault == FAST_STALE_TX)
        call->tx_end_us -= 100000;
    if (fake.fault == FAST_FUTURE_TX)
        call->tx_end_us += 100000;
    call->keys[0] = fake.kb1;
    call->keys[1] = fake.kb2;
    call->baud = 10417;
    if (fast && !fake.silent_fast) {
        uint8_t pdu[] = {0xc1, 0xe9, 0x8f};
        if (fake.fault == FAST_NEGATIVE)
            memcpy(pdu, "\x7f\x81\x11", 3);
        if (fake.fault == FAST_BAD_KEY)
            pdu[1] = 0x08;
        event_t *e = event(pdu, 3, true, fake.long_header);
        if (fake.fault == FAST_BAD_SOURCE) {
            e->bytes[2] = 0x11;
            e->bytes[e->length - 1] = kline_checksum(e->bytes, e->length - 1);
        }
        if (fake.fault == FAST_EXTRA)
            event(pdu, 3, true, false);
    }
    return fake.fault == INIT_FAILED ? BUS_ERR_INIT : 0;
}

int vif_bus_submit(vif_owner_t owner, vif_bus_t bus, const bus_msg_t *msg,
                   uint32_t flags, uint32_t sequence) {
    TEST_ASSERT_TRUE(fake.held);
    TEST_ASSERT_EQUAL_INT(fake.sequence, sequence);
    TEST_ASSERT_EQUAL_INT(BUS_TX_CHECK_RX | BUS_TX_NO_CHECKSUM, flags);
    TEST_ASSERT_EQUAL_INT(6, msg->len);
    TEST_ASSERT_EQUAL_MEM(fake.kwp ? "\xc2\x33\xf1\x09\x02\xf1"
                                   : "\x68\x6a\xf1\x09\x02\xce",
                          msg->data, 6);
    TEST_ASSERT_EQUAL_INT(fake.kwp ? BUS_KLINE_FRAME_ISO14230
                                   : BUS_KLINE_FRAME_DISCOVERY,
                          fake.frame_mode);
    ++fake.sends;
    fake.tx_start = (uint32_t)esp_timer_get_time();
    fake.count = fake.next = 0;
    fake.scheduled = false;
    if (fake.silent_vin)
        return 0;
    if (fake.fault == RECORD_NEGATIVE)
        event((uint8_t[]){0x7f, 9, 0x78}, 3, fake.kwp, false);
    else if (fake.single) {
        uint8_t pdu[20] = {0x49, 2, 1};
        memcpy(pdu + 3, good, 17);
        if (fake.fault == BAD_VIN)
            pdu[11] = '0';
        event(pdu, 20, fake.kwp, fake.long_header);
    } else {
        for (unsigned i = 1; i <= (fake.fault == RECORD_PARTIAL ? 3u : 5u);
             ++i) {
            uint8_t pdu[7] = {0x49, 2, i};
            if (i == 1)
                pdu[6] = good[0];
            else
                memcpy(pdu + 3, good + 1 + (i - 2) * 4, 4);
            event(pdu, 7, fake.kwp, fake.long_header);
        }
    }
    if (fake.fault == RECORD_DUPLICATE)
        fake.events[1] = fake.events[0];
    if (fake.fault == RECORD_FOREIGN) {
        event_t *e = &fake.events[1];
        e->bytes[2] = 0x11;
        e->bytes[e->length - 1] = kline_checksum(e->bytes, e->length - 1);
    }
    if (fake.fault == RECORD_CHECKSUM)
        fake.events[0].bytes[3] ^= 1;
    if (fake.fault == RECORD_LATE)
        fake.events[1].delay = 1600;
    if (fake.fault == RECORD_EXTRA)
        event((uint8_t[]){0x7f, 9, 0x31}, 3, fake.kwp, false);
    return 0;
}
bool vif_bus_tx_poll(vif_owner_t owner, vif_bus_t bus, bus_tx_result_t *out) {
    if (fake.fault == TX_STALLED)
        return false;
    fake_clock_advance_ms(1);
    fake.tx_end = (uint32_t)esp_timer_get_time();
    *out = (bus_tx_result_t){.complete = true,
                             .started = true,
                             .ended = true,
                             .started_us = fake.tx_start,
                             .ended_us = fake.tx_end,
                             .status = fake.fault == TX_FAILED ? BUS_ERR_ECHO
                                       : fake.fault == TX_PENDING
                                           ? BUS_ERR_RX_PENDING
                                           : 0};
    return true;
}
void vif_bus_tx_cancel(vif_owner_t owner, vif_bus_t bus) {
    fake.cancelled_tx = true;
}
int vif_bus_tx_wait(vif_owner_t owner, vif_bus_t bus) { return 0; }
int vif_bus_recv(vif_owner_t owner, vif_bus_t bus, bus_msg_t *msg,
                 TickType_t wait) {
    TEST_ASSERT_TRUE(fake.held);
    if (fake.fault == FAST_PARTIAL && !fake.sends) {
        fake.residual = true;
        fake_clock_advance_ms(wait);
        return BUS_ERR_TIMEOUT;
    }
    if (fake.next < fake.count) {
        event_t *e = &fake.events[fake.next];
        if (!fake.scheduled) {
            fake.due = fake_clock_ms() + e->delay;
            fake.scheduled = true;
        }
        if (fake.due <= fake_clock_ms() + wait) {
            if (fake.due > fake_clock_ms())
                fake_clock_advance_ms(fake.due - fake_clock_ms());
            ++fake.next;
            fake.scheduled = false;
            TEST_ASSERT(e->length <= msg->cap);
            memcpy(msg->data, e->bytes, e->length);
            msg->len = e->length;
            msg->sequence = ++fake.sequence;
            msg->timestamp_us = (uint32_t)esp_timer_get_time();
            fake.last_rx = msg->timestamp_us;
            if (fake.sends && fake.fault == RECORD_STATUS)
                msg->status = BUS_RX_BREAK;
            if (fake.sends && fake.fault == RECORD_LOSS)
                msg->sequence = ++fake.sequence;
            if (fake.sends && fake.fault == RECORD_STALE)
                msg->timestamp_us = fake.tx_start;
            if (fake.sends && fake.fault == RECORD_FUTURE)
                msg->timestamp_us += 1000;
            return e->length;
        }
    }
    fake_clock_advance_ms(wait);
    return BUS_ERR_TIMEOUT;
}

static void run(vin_status_t expected) {
    vin_result_t out;
    memset(&out, 0xa5, sizeof(out));
    TEST_ASSERT_EQUAL_INT(expected, obd_kline_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(expected == VIN_OK ? '1' : 0, out.text[0]);
    if (expected == VIN_OK)
        TEST_ASSERT_EQUAL_STRING(good, out.text);
}

TEST(invalid_inputs_clear_the_result_without_opening_kline) {
    const vin_owner_t *invalid[] = {NULL, &(vin_owner_t){.poll = poll},
                                    &(vin_owner_t){.current = current}};
    const vin_result_t empty = {0};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        vin_result_t out;
        memset(&out, 0xa5, sizeof(out));
        TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_kline_read(invalid[i], &out));
        TEST_ASSERT_EQUAL_MEM(&empty, &out, sizeof(out));
    }
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_kline_read(&owner, NULL));
    TEST_ASSERT_EQUAL_INT(0, fake.opens);
}
TEST(fast_kwp_accepts_records_or_a_single_vin_and_never_runs_slow_init) {
    for (unsigned mode = 0; mode < 3; ++mode) {
        td_setup();
        fake.single = mode != 0;
        fake.long_header = mode == 2;
        run(VIN_OK);
        TEST_ASSERT_EQUAL_INT(1, fake.fasts);
        TEST_ASSERT_EQUAL_INT(0, fake.slows);
        TEST_ASSERT_EQUAL_INT(1, fake.sends);
        TEST_ASSERT_EQUAL_INT(1, fake.closes);
        TEST_ASSERT(fake.barriers >= 3);
        /* P3 starts with the final VIN record, including a single KWP reply. */
        uint32_t elapsed = (uint32_t)esp_timer_get_time() - fake.last_rx;
        TEST_ASSERT(elapsed >= 5000000 && elapsed < 5002000);
    }
}
TEST(only_a_silent_fast_wake_permits_a_fresh_slow_iso_or_kwp_session) {
    const uint8_t keys[][2] = {{8, 8}, {0x94, 0x94}, {0xe9, 0x8f}};
    for (unsigned i = 0; i < 3; ++i) {
        td_setup();
        fake.silent_fast = true;
        fake.kb1 = keys[i][0];
        fake.kb2 = keys[i][1];
        run(VIN_OK);
        TEST_ASSERT_EQUAL_INT(2, fake.opens);
        TEST_ASSERT_EQUAL_INT(2, fake.closes);
        TEST_ASSERT_EQUAL_INT(1, fake.fasts);
        TEST_ASSERT_EQUAL_INT(1, fake.slows);
        TEST_ASSERT_EQUAL_INT(1, fake.sends);
    }
}
TEST(five_baud_fallback_inherits_the_original_reader_deadline) {
    fake.silent_fast = true;
    fake.init_ms = 30000;
    run(VIN_TIMEOUT);
    TEST_ASSERT_EQUAL_INT(1, fake.fasts);
    TEST_ASSERT_EQUAL_INT(1, fake.slows);
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
    TEST_ASSERT_EQUAL_INT(2, fake.closes);
}
TEST(fast_rejection_invalid_keys_and_partial_traffic_never_permit_slow) {
    const enum fault faults[] = {FAST_NEGATIVE, FAST_BAD_KEY, FAST_BAD_SOURCE,
                                 FAST_PARTIAL, FAST_EXTRA};
    const vin_status_t statuses[] = {VIN_UNAVAILABLE, VIN_INVALID, VIN_INVALID,
                                     VIN_IO_ERROR, VIN_CONFLICT};
    for (unsigned i = 0; i < 5; ++i) {
        td_setup();
        fake.fault = faults[i];
        run(statuses[i]);
        TEST_ASSERT_EQUAL_INT(0, fake.slows);
        TEST_ASSERT_EQUAL_INT(0, fake.sends);
        TEST_ASSERT_FALSE(fake.held);
    }
}
TEST(answered_fast_init_with_a_silent_vin_does_not_start_five_baud) {
    fake.silent_vin = true;
    run(VIN_UNAVAILABLE);
    TEST_ASSERT_EQUAL_INT(0, fake.slows);
    TEST_ASSERT_EQUAL_INT(1, fake.sends);
}
TEST(a_silent_wake_needs_a_fresh_confirmed_transmit_timestamp) {
    for (unsigned future = 0; future < 2; ++future) {
        td_setup();
        fake.silent_fast = true;
        fake.fault = future ? FAST_FUTURE_TX : FAST_STALE_TX;
        run(VIN_CONFLICT);
        TEST_ASSERT_EQUAL_INT(0, fake.slows);
        TEST_ASSERT_EQUAL_INT(0, fake.sends);
    }
}
TEST(a_late_second_record_cannot_extend_the_reply_window) {
    fake.fault = RECORD_LATE;
    run(VIN_INVALID);
    TEST_ASSERT_EQUAL_INT(0, fake.slows);
}
TEST(a_reply_queued_by_the_worker_at_the_deadline_cannot_count_as_silence) {
    fake.silent_fast = true;
    fake.fault = FAST_BOUNDARY;
    run(VIN_CONFLICT);
    TEST_ASSERT_EQUAL_INT(0, fake.slows);
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
}
TEST(partial_duplicate_foreign_faulty_stale_or_trailing_records_never_publish) {
    const enum fault faults[] = {
        RECORD_PARTIAL, RECORD_DUPLICATE, RECORD_FOREIGN, RECORD_CHECKSUM,
        RECORD_STATUS,  RECORD_LOSS,      RECORD_STALE,   RECORD_FUTURE,
        RECORD_EXTRA,   RECORD_NEGATIVE,  BAD_VIN};
    const vin_status_t statuses[] = {
        VIN_INVALID,  VIN_CONFLICT,    VIN_CONFLICT,        VIN_INVALID,
        VIN_IO_ERROR, VIN_IO_ERROR,    VIN_CONFLICT,        VIN_CONFLICT,
        VIN_CONFLICT, VIN_UNAVAILABLE, VIN_NEEDS_CORRECTION};
    for (unsigned i = 0; i < sizeof(faults) / sizeof(faults[0]); ++i) {
        td_setup();
        fake.fault = faults[i];
        fake.single = faults[i] == BAD_VIN;
        run(statuses[i]);
        TEST_ASSERT_EQUAL_INT(0, fake.slows);
    }
}
TEST(transmit_and_cleanup_failures_stop_without_a_second_attempt) {
    const enum fault faults[] = {TX_FAILED,     TX_STALLED,    TX_PENDING,
                                 CLOSE_FAILED,  CLOSE_CHANGED, OPEN_RETAINED,
                                 CONFIG_FAILED, INIT_FAILED};
    for (unsigned i = 0; i < sizeof(faults) / sizeof(faults[0]); ++i) {
        td_setup();
        fake.fault = faults[i];
        run(faults[i] == TX_PENDING      ? VIN_CONFLICT
            : faults[i] == CLOSE_CHANGED ? VIN_CANCELLED
            : faults[i] == CONFIG_FAILED ? VIN_BUSY
                                         : VIN_IO_ERROR);
        TEST_ASSERT_EQUAL_INT(0, fake.slows);
        TEST_ASSERT_EQUAL_INT(faults[i] == CLOSE_FAILED, fake.held);
        TEST_ASSERT_EQUAL_INT(faults[i] == TX_STALLED, fake.cancelled_tx);
    }
    td_setup();
    fake.silent_fast = true;
    fake.fault = CLOSE_FAILED;
    run(VIN_IO_ERROR);
    TEST_ASSERT_EQUAL_INT(0, fake.slows);
}
TEST(cancellation_and_recovery_are_latched_before_fallback_or_publication) {
    for (unsigned recovery = 0; recovery < 2; ++recovery) {
        td_setup();
        if (recovery)
            fake.abort_at = 100;
        else
            fake.cancel_at = 100;
        run(VIN_CANCELLED);
        TEST_ASSERT_EQUAL_INT(0, fake.slows);
        TEST_ASSERT_EQUAL_INT(0, fake.sends);
        TEST_ASSERT_FALSE(fake.held);
    }
}
TEST(existing_claims_and_dead_owners_do_not_open_a_new_session) {
    fake.held = true;
    run(VIN_BUSY);
    TEST_ASSERT_EQUAL_INT(0, fake.opens);
    td_setup();
    fake.foreign = true;
    run(VIN_BUSY);
    TEST_ASSERT_EQUAL_INT(0, fake.closes);
    td_setup();
    fake.live = false;
    run(VIN_CANCELLED);
    TEST_ASSERT_EQUAL_INT(0, fake.opens);
}
TEST(kline_receive_timestamps_can_roll_over_during_initialization) {
    fake_clock_advance_ms(UINT32_MAX / 1000 - 3);
    run(VIN_OK);
}

TEST(expiry_or_cancellation_after_wake_cannot_publish_a_completed_vin) {
    fake.init_ms = 60001;
    run(VIN_TIMEOUT);
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
    TEST_ASSERT_FALSE(fake.held);
    td_setup();
    fake.single = true;
    fake.cancel_at = 1000;
    run(VIN_CANCELLED);
    TEST_ASSERT_EQUAL_INT(1, fake.sends);
    TEST_ASSERT_FALSE(fake.held);
}
