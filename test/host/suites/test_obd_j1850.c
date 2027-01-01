/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "esp_timer.h"
#include "fake_clock.h"
#include "j1850_common.h"
#include "obd_j1850.h"
#include "td_test.h"
#include "vif.h"

#define PWM VIF_BUS_J1850_PWM
#define VPW VIF_BUS_J1850_VPW

static const char good[] = "1HGEJ6622TA000001";
typedef struct {
    uint8_t data[J1850_MAX_FRAME];
    size_t len;
    uint32_t after_tx_us;
    bool on_drain;
} frame_t;
typedef struct {
    frame_t frames[12];
    unsigned count, next;
} script_t;

/* Each listen, the fresh pre-request drain and the replies have independent
 * inputs. Only reopening the bus resets its receive sequence. */
static struct {
    script_t pwm, vpw, drain, replies, *rx;
    vif_bus_t held, target;
    unsigned opens, closes, sends, fail_close, cancel_at;
    bus_stats_t pwm_stats, reply_stats;
    bus_param_t fail_param;
    uint32_t sequence, start, end;
    bool live, passive, no_retries, duplicates, retained, rejected;
    bool stalled, cancelled, waited, pending, tx_failed, stale, loss;
} fake;

void td_setup(void) {
    fake_clock_reset();
    memset(&fake, 0, sizeof(fake));
    fake.live = true;
}

static bool current(uint32_t generation) {
    return fake.live && generation == 7;
}
static bool poll(void *ctx) {
    return !fake.cancel_at || fake_clock_ms() < fake.cancel_at;
}
static const vin_owner_t owner = {
    .generation = 7, .current = current, .poll = poll};
bool vif_shell_abort_pending(void) { return false; }

static void frame(script_t *script, const uint8_t *data, size_t len) {
    TEST_ASSERT(script->count < sizeof(script->frames) / sizeof(frame_t));
    TEST_ASSERT(len < J1850_MAX_FRAME);
    frame_t *f = &script->frames[script->count++];
    memcpy(f->data, data, len);
    f->data[len] = j1850_crc(data, len);
    f->len = len + 1;
}

static void traffic(script_t *script, unsigned count) {
    for (unsigned i = 0; i < count; ++i)
        frame(script, (uint8_t[]){0x68, 0x22, 0x10, i}, 4);
}

static void record(uint8_t header, uint8_t source, unsigned index,
                   const char *vin) {
    uint8_t bytes[10] = {header, 0x6b, source, 0x49, 2, index};
    if (index == 1)
        bytes[9] = vin[0];
    else
        memcpy(bytes + 6, vin + 1 + 4 * (index - 2), 4);
    frame(&fake.replies, bytes, sizeof(bytes));
}

vif_bus_t vif_bus_current(vif_owner_t who, vif_bus_t bus) {
    TEST_ASSERT_EQUAL_INT(VIF_OWNER_SHELL, who);
    TEST_ASSERT(bus == PWM || bus == VPW);
    return fake.held;
}
bool vif_bus_is_open(vif_owner_t who, vif_bus_t bus) {
    return vif_bus_current(who, bus) == bus;
}
esp_err_t vif_bus_open(vif_owner_t who, vif_bus_t bus,
                       const vif_bus_cfg_t *cfg) {
    TEST_ASSERT_EQUAL_INT(VIF_BUS_NONE, vif_bus_current(who, bus));
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
    ++fake.opens;
    if (fake.rejected)
        return ESP_ERR_INVALID_STATE;
    fake.held = bus;
    fake.sequence = 0;
    fake.passive = cfg && cfg->listen_only;
    if (fake.passive) {
        TEST_ASSERT_EQUAL_INT(fake.opens == 1 ? PWM : VPW, bus);
        fake.rx = bus == PWM ? &fake.pwm : &fake.vpw;
    } else {
        TEST_ASSERT_EQUAL_INT(fake.target, bus);
        fake.rx = &fake.drain;
    }
    return fake.retained ? ESP_FAIL : ESP_OK;
}
esp_err_t vif_bus_close(vif_owner_t who, vif_bus_t bus) {
    TEST_ASSERT_TRUE(vif_bus_is_open(who, bus));
    if (++fake.closes == fake.fail_close)
        return ESP_FAIL;
    if (fake.passive && fake.rx->next >= 2)
        fake.target = bus;
    fake.held = VIF_BUS_NONE;
    return ESP_OK;
}

int vif_bus_param_set(vif_owner_t who, vif_bus_t bus, bus_param_t key,
                      uint32_t value) {
    TEST_ASSERT_TRUE(vif_bus_is_open(who, bus));
    TEST_ASSERT_FALSE(fake.passive);
    if (key == fake.fail_param)
        return BUS_ERR_UNSUPPORTED;
    if (key == BUS_P_TX_RETRIES)
        fake.no_retries = value == 0;
    else if (key == BUS_P_DUPLICATE_MS)
        fake.duplicates = value == (bus == PWM ? 5 : 20);
    else
        return BUS_ERR_UNSUPPORTED;
    return 0;
}
int vif_bus_stats(vif_bus_t bus, bus_stats_t *out) {
    TEST_ASSERT_EQUAL_INT(fake.held, bus);
    if (fake.rx == &fake.pwm)
        *out = fake.pwm_stats;
    else if (fake.rx == &fake.replies)
        *out = fake.reply_stats;
    else
        *out = (bus_stats_t){0};
    return 0;
}
int vif_bus_recv(vif_owner_t who, vif_bus_t bus, bus_msg_t *msg,
                 TickType_t wait) {
    TEST_ASSERT_TRUE(vif_bus_is_open(who, bus));
    if (fake.rx->next == fake.rx->count) {
        fake_clock_advance_ms(wait);
        return BUS_ERR_TIMEOUT;
    }
    frame_t *f = &fake.rx->frames[fake.rx->next];
    /* A frame can be dequeued on the final drain but stamped before it. */
    uint32_t now = (uint32_t)esp_timer_get_time();
    if ((f->on_drain && wait) ||
        (f->after_tx_us && now - fake.end < f->after_tx_us)) {
        fake_clock_advance_ms(wait);
        return BUS_ERR_TIMEOUT;
    }
    ++fake.rx->next;
    TEST_ASSERT(f->len <= msg->cap);
    memcpy(msg->data, f->data, f->len);
    msg->len = f->len;
    msg->sequence = ++fake.sequence;
    msg->timestamp_us = f->after_tx_us ? fake.end + f->after_tx_us : now;
    if (!f->len)
        msg->status = BUS_RX_BUFFER_OVERFLOW;
    if (fake.sends && fake.stale)
        msg->timestamp_us = fake.end;
    if (fake.sends && fake.loss)
        ++msg->sequence;
    return f->len;
}

int vif_bus_submit(vif_owner_t who, vif_bus_t bus, const bus_msg_t *msg,
                   uint32_t flags, uint32_t sequence) {
    TEST_ASSERT_TRUE(vif_bus_is_open(who, bus));
    TEST_ASSERT_FALSE(fake.passive);
    TEST_ASSERT_TRUE(fake.no_retries && fake.duplicates);
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
    TEST_ASSERT_EQUAL_INT(fake.drain.count, sequence);
    TEST_ASSERT_EQUAL_INT(BUS_TX_CHECK_RX, flags);
    TEST_ASSERT_EQUAL_INT(5, msg->len);
    TEST_ASSERT_EQUAL_MEM(bus == PWM ? "\x61\x6a\xf1\x09\x02"
                                     : "\x68\x6a\xf1\x09\x02",
                          msg->data, 5);
    ++fake.sends;
    fake.start = (uint32_t)esp_timer_get_time();
    return 0;
}
bool vif_bus_tx_poll(vif_owner_t who, vif_bus_t bus, bus_tx_result_t *out) {
    if (fake.stalled)
        return false;
    if (fake.pending) {
        *out =
            (bus_tx_result_t){.complete = true, .status = BUS_ERR_RX_PENDING};
        return true;
    }
    fake_clock_advance_ms(1);
    fake.end = (uint32_t)esp_timer_get_time();
    *out = (bus_tx_result_t){.started = true,
                             .ended = true,
                             .complete = true,
                             .started_us = fake.start,
                             .ended_us = fake.end,
                             .status = fake.tx_failed ? BUS_ERR_TX_FAILED : 0};
    fake.rx = &fake.replies;
    return true;
}
void vif_bus_tx_cancel(vif_owner_t who, vif_bus_t bus) {
    fake.cancelled = true;
}
int vif_bus_tx_wait(vif_owner_t who, vif_bus_t bus) {
    fake.waited = true;
    return 0;
}

static vin_status_t run(void) {
    vin_result_t out;
    memset(&out, 0xa5, sizeof(out));
    vin_status_t status = obd_j1850_read(&owner, &out);
    if (status == VIN_OK)
        TEST_ASSERT_EQUAL_STRING(good, out.text);
    else
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    TEST_ASSERT_EQUAL_INT(fake.rejected ? 0 : fake.opens, fake.closes);
    return status;
}

TEST(only_the_confirmed_modulation_is_reopened_for_one_mode09_request) {
    for (unsigned vpw = 0; vpw < 2; ++vpw) {
        td_setup();
        traffic(&fake.pwm, vpw ? 1 : 2);
        traffic(&fake.vpw, 2);
        traffic(&fake.drain, 1);
        traffic(&fake.replies, 1);
        for (unsigned i = 1; i <= 5; ++i)
            record(vpw ? 0x48 : 0x41, 0x10, i, good);
        if (vpw)
            fake_clock_advance_ms(UINT32_MAX / 1000 - 10);
        TEST_ASSERT_EQUAL_INT(VIN_OK, run());
        TEST_ASSERT_EQUAL_INT(2 + vpw, fake.opens);
        TEST_ASSERT_EQUAL_INT(1, fake.sends);
        TEST_ASSERT_EQUAL_INT(vpw ? VPW : PWM, fake.target);
        uint32_t elapsed = (uint32_t)esp_timer_get_time() - fake.end;
        TEST_ASSERT(elapsed >= 1500000 && elapsed < 1502000);
    }
}

TEST(quiet_buses_or_one_frame_each_never_authorize_a_request) {
    for (unsigned count = 0; count < 2; ++count) {
        td_setup();
        traffic(&fake.pwm, count);
        traffic(&fake.vpw, count);
        TEST_ASSERT_EQUAL_INT(VIN_ABSENT, run());
        TEST_ASSERT_EQUAL_INT(2, fake.opens);
        TEST_ASSERT_EQUAL_INT(0, fake.sends);
        int64_t elapsed = esp_timer_get_time();
        TEST_ASSERT(elapsed >= 700000 && elapsed < 703000);
    }
}

TEST(no_second_probe_follows_an_answerless_request) {
    traffic(&fake.pwm, 2);
    TEST_ASSERT_EQUAL_INT(VIN_ABSENT, run());
    TEST_ASSERT_EQUAL_INT(1, fake.sends);
    TEST_ASSERT_EQUAL_INT(2, fake.opens);
}

TEST(a_frame_received_after_the_listen_window_cannot_authorize_tx) {
    traffic(&fake.pwm, 2);
    fake.pwm.frames[1].on_drain = true;
    TEST_ASSERT_EQUAL_INT(VIN_ABSENT, run());
    TEST_ASSERT_EQUAL_INT(2, fake.pwm.next);
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
}

TEST(final_drain_uses_wire_time_and_excludes_the_deadline) {
    for (unsigned late = 0; late < 2; ++late) {
        td_setup();
        /* The 32-bit bus clock wraps between TX and the last record. */
        fake_clock_advance_ms(UINT32_MAX / 1000 - 100);
        traffic(&fake.pwm, 2);
        for (unsigned i = 1; i <= 5; ++i)
            record(0x41, 0x10, i, good);
        fake.replies.frames[4].on_drain = true;
        fake.replies.frames[4].after_tx_us = 1499999 + late;
        TEST_ASSERT_EQUAL_INT(late ? VIN_CONFLICT : VIN_OK, run());
        TEST_ASSERT_EQUAL_INT(5, fake.replies.next);
        TEST_ASSERT_EQUAL_INT(1, fake.sends);
    }
}

TEST(configuration_failure_never_sends_or_retries_on_another_bus) {
    for (unsigned i = 0; i < 2; ++i) {
        td_setup();
        traffic(&fake.pwm, 2);
        fake.fail_param = i ? BUS_P_TX_RETRIES : BUS_P_DUPLICATE_MS;
        TEST_ASSERT_EQUAL_INT(VIN_IO_ERROR, run());
        TEST_ASSERT_EQUAL_INT(0, fake.sends);
        TEST_ASSERT_EQUAL_INT(2, fake.opens);
    }
}

TEST(loss_after_confirmation_or_rx_at_admission_stops_discovery) {
    traffic(&fake.pwm, 2);
    /* The driver reports a lost capture after draining its queue. */
    ++fake.pwm.count;
    TEST_ASSERT_EQUAL_INT(VIN_IO_ERROR, run());
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
    TEST_ASSERT_EQUAL_INT(1, fake.opens);
    td_setup();
    traffic(&fake.pwm, 2);
    fake.pending = true;
    TEST_ASSERT_EQUAL_INT(VIN_CONFLICT, run());
    TEST_ASSERT_EQUAL_INT(1, fake.sends);
    TEST_ASSERT_EQUAL_INT(2, fake.opens);
}

TEST(wrong_modulation_noise_is_distinct_from_loss_or_a_damaged_capture) {
    fake.pwm_stats.rx_frame_err = 1;
    traffic(&fake.vpw, 2);
    TEST_ASSERT_EQUAL_INT(VIN_ABSENT, run());
    TEST_ASSERT_EQUAL_INT(VPW, fake.target);
    TEST_ASSERT_EQUAL_INT(1, fake.sends);
    td_setup();
    fake.pwm_stats.rx_dropped = 1;
    TEST_ASSERT_EQUAL_INT(VIN_IO_ERROR, run());
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
    TEST_ASSERT_EQUAL_INT(1, fake.opens);
    td_setup();
    fake.pwm_stats.rx_frame_err = 1;
    traffic(&fake.pwm, 2);
    TEST_ASSERT_EQUAL_INT(VIN_IO_ERROR, run());
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
    TEST_ASSERT_EQUAL_INT(1, fake.opens);
}

TEST(bad_crc_or_competing_diagnostics_block_the_request) {
    traffic(&fake.pwm, 2);
    fake.pwm.frames[1].data[4] ^= 1;
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, run());
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
    TEST_ASSERT_EQUAL_INT(1, fake.opens);
    for (unsigned active = 0; active < 2; ++active) {
        td_setup();
        traffic(&fake.pwm, 2);
        frame(active ? &fake.drain : &fake.pwm,
              (uint8_t[]){0x61, 0x6a, 0xf1, 9, 2}, 5);
        TEST_ASSERT_EQUAL_INT(VIN_CONFLICT, run());
        TEST_ASSERT_EQUAL_INT(0, fake.sends);
        TEST_ASSERT_EQUAL_INT(1 + active, fake.opens);
    }
}

TEST(interleaved_ecus_must_each_complete_the_same_vin) {
    const vin_status_t expected[] = {VIN_OK, VIN_INVALID, VIN_CONFLICT};
    for (unsigned mode = 0; mode < 3; ++mode) {
        td_setup();
        traffic(&fake.pwm, 2);
        for (unsigned i = 1; i <= 5; ++i) {
            record(0x41, 0x10, i, good);
            if (mode != 1 || i < 5)
                record(0x41, 0x18, i, mode == 2 ? "1M8GDM9AXKP042788" : good);
        }
        TEST_ASSERT_EQUAL_INT(expected[mode], run());
    }
}

TEST(a_complete_vin_cannot_hide_a_late_second_ecu) {
    const struct {
        const char *vin;
        unsigned records;
        vin_status_t expected;
    } cases[] = {{"1M8GDM9AXKP042788", 5, VIN_CONFLICT},
                 {"1HGEJ6620TA000001", 5, VIN_NEEDS_CORRECTION},
                 {good, 1, VIN_INVALID},
                 {NULL, 0, VIN_UNAVAILABLE}};
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        td_setup();
        traffic(&fake.vpw, 2);
        for (unsigned n = 1; n <= 5; ++n)
            record(0x48, 0x10, n, good);
        if (!cases[i].vin)
            frame(&fake.replies, (uint8_t[]){0x48, 0x6b, 0x18, 0x7f, 9, 0x31},
                  6);
        for (unsigned n = 1; n <= cases[i].records; ++n)
            record(0x48, 0x18, n, cases[i].vin);
        fake.replies.frames[5].after_tx_us = 1490000;
        TEST_ASSERT_EQUAL_INT(cases[i].expected, run());
        TEST_ASSERT_EQUAL_INT(1, fake.sends);
    }
}

TEST(rejection_and_too_many_sources_are_terminal) {
    traffic(&fake.pwm, 2);
    frame(&fake.replies, (uint8_t[]){0x41, 0x6b, 0x10, 0x7f, 9, 0x31}, 6);
    TEST_ASSERT_EQUAL_INT(VIN_UNAVAILABLE, run());
    td_setup();
    traffic(&fake.pwm, 2);
    for (unsigned i = 0; i < 9; ++i)
        record(0x41, 0x10 + i, 1, good);
    TEST_ASSERT_EQUAL_INT(VIN_CONFLICT, run());
}

TEST(invalid_or_unreliable_replies_cannot_publish_a_vin) {
    enum {
        HEADER,
        SOURCE,
        DUPLICATE,
        DIGIT,
        CRC,
        STALE,
        LOSS,
        DROPPED,
        MISSING_ECHO
    };
    const vin_status_t errors[] = {
        [HEADER] = VIN_CONFLICT,       [SOURCE] = VIN_CONFLICT,
        [DUPLICATE] = VIN_CONFLICT,    [DIGIT] = VIN_NEEDS_CORRECTION,
        [CRC] = VIN_INVALID,           [STALE] = VIN_CONFLICT,
        [LOSS] = VIN_IO_ERROR,         [DROPPED] = VIN_IO_ERROR,
        [MISSING_ECHO] = VIN_IO_ERROR,
    };
    for (unsigned fault = HEADER; fault <= MISSING_ECHO; ++fault) {
        td_setup();
        traffic(&fake.pwm, 2);
        for (unsigned i = 1; i <= 5; ++i)
            record(fault == HEADER ? 0x48 : 0x41, fault == SOURCE ? 0xf1 : 0x10,
                   fault == DUPLICATE && i == 2 ? 1 : i,
                   fault == DIGIT ? "1HGEJ6620TA000001" : good);
        if (fault == CRC)
            fake.replies.frames[4].data[10] ^= 1;
        fake.stale = fault == STALE;
        fake.loss = fault == LOSS;
        fake.reply_stats.rx_bad_checksum = fault == DROPPED;
        fake.reply_stats.tx_echo_missing = fault == MISSING_ECHO;
        TEST_ASSERT_EQUAL_INT(errors[fault], run());
        TEST_ASSERT_EQUAL_INT(1, fake.sends);
    }
}

TEST(tx_failure_cancellation_or_failed_cleanup_ends_the_scan) {
    enum { TX_FAILED, STALLED, CANCEL, ACTIVE_CLOSE, PASSIVE_CLOSE, RETAINED };
    for (unsigned fault = TX_FAILED; fault <= RETAINED; ++fault) {
        td_setup();
        traffic(&fake.pwm, 2);
        for (unsigned i = 1; i <= 5; ++i)
            record(0x41, 0x10, i, good);
        fake.tx_failed = fault == TX_FAILED;
        fake.stalled = fault == STALLED;
        fake.cancel_at = fault == CANCEL ? 100 : 0;
        fake.fail_close = fault == ACTIVE_CLOSE    ? 2
                          : fault == PASSIVE_CLOSE ? 1
                                                   : 0;
        fake.retained = fault == RETAINED;
        TEST_ASSERT_EQUAL_INT(fault == CANCEL ? VIN_CANCELLED : VIN_IO_ERROR,
                              run());
        TEST_ASSERT_EQUAL_INT(fault <= ACTIVE_CLOSE, fake.sends);
        if (fake.stalled)
            TEST_ASSERT(fake.cancelled && fake.waited);
    }
}

TEST(invalid_arguments_clear_the_result_before_any_bus_open) {
    const vin_owner_t *invalid[] = {NULL, &(vin_owner_t){.current = current},
                                    &(vin_owner_t){.poll = poll}};
    const vin_result_t empty = {0};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        vin_result_t out;
        memset(&out, 0xa5, sizeof(out));
        TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_j1850_read(invalid[i], &out));
        TEST_ASSERT_EQUAL_MEM(&empty, &out, sizeof(out));
    }
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, obd_j1850_read(&owner, NULL));
    TEST_ASSERT_EQUAL_INT(0, fake.opens);
}

TEST(busy_or_disconnected_callers_do_not_touch_existing_claims) {
    fake.held = VPW;
    TEST_ASSERT_EQUAL_INT(VIN_BUSY, run());
    TEST_ASSERT_EQUAL_INT(0, fake.opens);
    td_setup();
    fake.rejected = true;
    TEST_ASSERT_EQUAL_INT(VIN_BUSY, run());
    TEST_ASSERT_EQUAL_INT(1, fake.opens);
    td_setup();
    fake.live = false;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, run());
    TEST_ASSERT_EQUAL_INT(0, fake.opens);
    td_setup();
    fake.cancel_at = 100;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, run());
    TEST_ASSERT_EQUAL_INT(1, fake.opens);
    TEST_ASSERT_EQUAL_INT(0, fake.sends);
}
