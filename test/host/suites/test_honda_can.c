/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "esp_timer.h"
#include "can_bus.h"
#include "fake_clock.h"
#include "honda_can.h"
#include "td_test.h"
#include "vif.h"

#define RX(a) (CAN_EFF_FLAG | 0x18daf100u | (a))
#define TX(a) (CAN_EFF_FLAG | 0x18da00f1u | ((uint32_t)(a) << 8))

typedef struct {
    unsigned opened, after_tx, delay;
    uint32_t due, status;
    bool scheduled, stale, future, lost;
    struct can_frame frame;
} event_t;
static event_t events[600];
static struct can_frame writes[160];
static unsigned event_count, event_next, write_count, sent, opens, closes;
static unsigned fail_close, lose_close, fail_tx, stall_tx, cancel_at, fail_open;
static unsigned abort_at, pending_tx, admissions;
static bool admission_queued, admission_diagnostic;
static bool held, live, auxiliary, listening, foreign, retained_open;
static uint32_t sequence, tx_started;
static bool tx_cancelled;

void td_setup(void) {
    fake_clock_reset();
    memset(events, 0, sizeof(events));
    memset(writes, 0, sizeof(writes));
    event_count = event_next = write_count = sent = opens = closes = 0;
    fail_close = lose_close = fail_tx = stall_tx = cancel_at = fail_open = 0;
    abort_at = pending_tx = admissions = 0;
    admission_queued = admission_diagnostic = false;
    held = auxiliary = listening = foreign = retained_open = tx_cancelled =
        false;
    live = true;
    sequence = tx_started = 0;
}
static bool current(uint32_t generation) { return live && generation == 12; }
static bool poll(void *ctx) {
    if (cancel_at && fake_clock_ms() >= cancel_at)
        live = false;
    return live;
}
static const vin_owner_t owner = {
    .generation = 12, .current = current, .poll = poll};
bool can_bus_aux(void) { return auxiliary; }
bool vif_shell_abort_pending(void) {
    return abort_at && fake_clock_ms() >= abort_at;
}
vif_bus_t vif_bus_current(vif_owner_t who, vif_bus_t bus) {
    TEST_ASSERT_EQUAL_INT(VIF_OWNER_SHELL, who);
    TEST_ASSERT_EQUAL_INT(VIF_BUS_CAN, bus);
    return held ? VIF_BUS_CAN : VIF_BUS_NONE;
}
bool vif_bus_is_open(vif_owner_t who, vif_bus_t bus) { return held; }
esp_err_t vif_bus_open(vif_owner_t who, vif_bus_t bus,
                       const vif_bus_cfg_t *cfg) {
    TEST_ASSERT_EQUAL_INT(VIF_OWNER_SHELL, who);
    TEST_ASSERT_EQUAL_INT(VIF_BUS_CAN, bus);
    TEST_ASSERT_FALSE(held);
    TEST_ASSERT_EQUAL_INT(500000, cfg->bitrate);
    TEST_ASSERT_TRUE(cfg->manual_recovery);
    TEST_ASSERT_TRUE(cfg->single_shot);
    ++opens;
    if (foreign)
        return ESP_ERR_INVALID_STATE;
    if (fail_open == opens) {
        held = retained_open;
        return ESP_FAIL;
    }
    held = true;
    listening = cfg->listen_only;
    TEST_ASSERT_EQUAL_INT(opens == 1, listening);
    sequence = 0;
    return ESP_OK;
}
esp_err_t vif_bus_close(vif_owner_t who, vif_bus_t bus) {
    TEST_ASSERT_TRUE(held);
    ++closes;
    if (lose_close == closes)
        live = false;
    if (fail_close == closes)
        return ESP_FAIL;
    held = false;
    return ESP_OK;
}
int vif_bus_submit(vif_owner_t who, vif_bus_t bus, const bus_msg_t *msg,
                   uint32_t flags, uint32_t rx_sequence) {
    TEST_ASSERT_TRUE(held);
    TEST_ASSERT_FALSE(listening);
    TEST_ASSERT_EQUAL_INT(VIF_OWNER_SHELL, who);
    TEST_ASSERT_EQUAL_INT(VIF_BUS_CAN, bus);
    bool request = msg->data[0] >> 4 != 3;
    TEST_ASSERT_EQUAL_INT(BUS_TX_WAIT_DONE | (request ? BUS_TX_CHECK_RX : 0),
                          flags);
    TEST_ASSERT_EQUAL_INT(sequence, rx_sequence);
    TEST_ASSERT(sent < write_count);
    const struct can_frame *expected = &writes[sent++];
    TEST_ASSERT_EQUAL_INT(expected->id, msg->id);
    TEST_ASSERT_EQUAL_INT(expected->dlc, msg->len);
    TEST_ASSERT_EQUAL_MEM(expected->data, msg->data, msg->len);
    tx_started = (uint32_t)esp_timer_get_time();
    ++admissions;
    return 0;
}
bool vif_bus_tx_poll(vif_owner_t who, vif_bus_t bus, bus_tx_result_t *out) {
    if (pending_tx && pending_tx == sent) {
        --sent; /* Admission refused; this frame did not reach the wire. */
        pending_tx = 0;
        admission_queued = true;
        *out =
            (bus_tx_result_t){.complete = true, .status = BUS_ERR_RX_PENDING};
        return true;
    }
    if (stall_tx == sent)
        return false;
    fake_clock_advance_ms(1);
    *out = (bus_tx_result_t){.complete = true,
                             .started = true,
                             .ended = true,
                             .started_us = tx_started,
                             .ended_us = (uint32_t)esp_timer_get_time(),
                             .status = fail_tx == sent ? BUS_ERR_TX_FAILED : 0};
    return true;
}
void vif_bus_tx_cancel(vif_owner_t who, vif_bus_t bus) { tx_cancelled = true; }
int vif_bus_tx_wait(vif_owner_t who, vif_bus_t bus) { return 0; }
int vif_bus_recv(vif_owner_t who, vif_bus_t bus, bus_msg_t *msg,
                 TickType_t wait) {
    TEST_ASSERT_TRUE(held);
    if (admission_queued) {
        admission_queued = false;
        memset(msg->data, 0, 8);
        msg->id = admission_diagnostic ? TX(16) : 0x123;
        msg->len = 8;
        msg->status = 0;
        msg->sequence = ++sequence;
        msg->timestamp_us = (uint32_t)esp_timer_get_time();
        return 8;
    }
    if (event_next < event_count) {
        event_t *event = &events[event_next];
        if (event->opened == opens && event->after_tx <= sent) {
            if (!event->scheduled) {
                event->due = fake_clock_ms() + event->delay;
                event->scheduled = true;
            }
            if (event->due <= fake_clock_ms() + wait) {
                if (event->due > fake_clock_ms())
                    fake_clock_advance_ms(event->due - fake_clock_ms());
                ++event_next;
                TEST_ASSERT(event->frame.dlc <= msg->cap);
                memcpy(msg->data, event->frame.data, event->frame.dlc);
                msg->id = event->frame.id;
                msg->len = event->frame.dlc;
                msg->status = event->status;
                sequence += event->lost ? 2 : 1;
                msg->sequence = sequence;
                msg->timestamp_us = (uint32_t)esp_timer_get_time();
                if (event->stale)
                    msg->timestamp_us = tx_started;
                if (event->future)
                    msg->timestamp_us += 1000;
                return msg->len;
            }
        }
    }
    fake_clock_advance_ms(wait);
    return BUS_ERR_TIMEOUT;
}

static event_t *event(unsigned opened, unsigned after_tx, uint32_t id,
                      const uint8_t data[8]) {
    TEST_ASSERT(event_count < sizeof(events) / sizeof(events[0]));
    event_t *e = &events[event_count++];
    *e = (event_t){.opened = opened,
                   .after_tx = after_tx,
                   .delay = 1,
                   .frame = {.id = id, .dlc = 8}};
    memcpy(e->frame.data, data, 8);
    return e;
}
static unsigned write_frame(uint32_t id, unsigned dlc, const uint8_t data[8]) {
    TEST_ASSERT(write_count < sizeof(writes) / sizeof(writes[0]));
    struct can_frame *frame = &writes[write_count++];
    *frame = (struct can_frame){.id = id, .dlc = dlc};
    memcpy(frame->data, data, dlc);
    return write_count;
}
static void background(void) { event(1, 0, 0x123, (uint8_t[8]){1, 2, 3}); }
static unsigned discovery(void) {
    return write_frame(CAN_EFF_FLAG | 0x18dbeff1u, 3, (uint8_t[8]){2, 0x3e, 0});
}
static unsigned request(uint8_t address, uint16_t did) {
    return write_frame(TX(address), 8,
                       (uint8_t[8]){3, 0x22, did >> 8, did & 255});
}
static void pdu(unsigned after_tx, uint8_t address, const uint8_t *data,
                size_t length) {
    uint8_t frame[8] = {0};
    if (length <= 7) {
        frame[0] = (uint8_t)length;
        memcpy(frame + 1, data, length);
        event(2, after_tx, RX(address), frame);
        return;
    }
    frame[0] = 0x10 | (length >> 8);
    frame[1] = length & 255;
    memcpy(frame + 2, data, 6);
    event(2, after_tx, RX(address), frame);
    unsigned fc = write_frame(TX(address), 8, (uint8_t[8]){0x30});
    unsigned sequence_number = 1;
    for (size_t offset = 6; offset < length; offset += 7) {
        memset(frame, 0, sizeof(frame));
        frame[0] = 0x20 | (sequence_number++ & 15);
        size_t n = length - offset < 7 ? length - offset : 7;
        memcpy(frame + 1, data + offset, n);
        event(2, fc, RX(address), frame);
    }
}
static void identity(uint8_t address) {
    unsigned tx = request(address, 0x2600);
    pdu(tx, address, (uint8_t[]){0x62, 0x26, 0, 1, 2, 3, 4}, 7);
}
static unsigned classification(void) {
    return write_frame(CAN_EFF_FLAG | 0x18db33f1u, 8, (uint8_t[8]){2, 1, 0x13});
}
static void prefix(uint8_t address) {
    background();
    unsigned tx = discovery();
    event(2, tx, RX(address), (uint8_t[8]){2, 0x7e, 0});
    identity(address);
    identity(address);
}
static void terminal_classification(void) {
    unsigned tx = classification();
    event(2, tx, RX(16), (uint8_t[8]){3, 0x7f, 1, 0x31});
}
static void vin(uint8_t address, unsigned suffix) {
    uint8_t data[128] = {0x62, 0xf1, 0x90, 17};
    memcpy(data + 4, "1HGEJ6622TA000001", 17);
    memset(data + 21, 0xa5, suffix);
    pdu(request(address, 0xf190), address, data, 21 + suffix);
}
static void run(vin_status_t expected) {
    vin_result_t out;
    memset(&out, 0xa5, sizeof(out));
    TEST_ASSERT_EQUAL_INT(expected, honda_can_read(&owner, &out));
    if (expected == VIN_OK) {
        TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
        TEST_ASSERT_EQUAL_INT(event_count, event_next);
        TEST_ASSERT_EQUAL_INT(write_count, sent);
    } else
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
}

TEST(a_fresh_passive_observation_allows_can_without_a_second_broadcast) {
    prefix(16);
    terminal_classification();
    vin(16, 0);
    run(VIN_OK);
    TEST_ASSERT_EQUAL_INT(2, opens);
    TEST_ASSERT_EQUAL_INT(2, closes);
    TEST_ASSERT_FALSE(held);
}
TEST(quiet_can_never_transmits_and_a_new_read_needs_its_own_observation) {
    run(VIN_NO_ENGINE);
    TEST_ASSERT_EQUAL_INT(1, opens);
    TEST_ASSERT_EQUAL_INT(1, closes);
    TEST_ASSERT_EQUAL_INT(0, sent);
    td_setup();
    prefix(16);
    terminal_classification();
    vin(16, 0);
    run(VIN_OK);
    event_count = event_next = write_count = sent = opens = closes = 0;
    run(VIN_NO_ENGINE);
    TEST_ASSERT_EQUAL_INT(0, sent);
}
TEST(raw304_retries_three_empty_operations_and_preserves_duplicate_order) {
    background();
    discovery();
    discovery();
    unsigned tx = discovery();
    event(2, tx, RX(14), (uint8_t[8]){2, 0x7e});
    event(2, tx, RX(16), (uint8_t[8]){2, 0x7e});
    event(2, tx, RX(14), (uint8_t[8]){2, 0x7e});
    identity(14);
    identity(16);
    identity(14);
    identity(14);
    terminal_classification();
    vin(14, 0);
    run(VIN_OK);
}
TEST(raw304_uses_its_pass_filter_and_only_the_first_49_records) {
    background();
    unsigned tx = discovery();
    event(2, tx, 0x7e8, (uint8_t[8]){2, 0x7e})->stale = true;
    for (unsigned i = 0; i < 49; ++i)
        event(2, tx, RX(0xee), (uint8_t[8]){2, 0x7e});
    event(2, tx, RX(14), (uint8_t[8]){2, 0x7e});
    run(VIN_NO_ENGINE);
    TEST_ASSERT_EQUAL_INT(1, sent);
}
TEST(raw304_rejects_more_than_255_positive_records) {
    background();
    unsigned tx = discovery();
    for (unsigned i = 0; i < 256; ++i)
        event(2, tx, RX(0xee), (uint8_t[8]){2, 0x7e});
    run(VIN_INVALID);
}
TEST(raw304_other_service_completions_restart_the_native_read_window) {
    background();
    unsigned tx = discovery();
    for (unsigned i = 0; i < 3; ++i)
        event(2, tx, RX(14), (uint8_t[8]){2, 0x42})->delay = 300;
    event(2, tx, RX(14), (uint8_t[8]){2, 0x7e})->delay = 300;
    identity(14);
    identity(14);
    terminal_classification();
    vin(14, 0);
    run(VIN_OK);
}
TEST(gateway_requires_c000_confirmation_without_extra_requests_or_waits) {
    for (unsigned confirmed = 0; confirmed < 2; ++confirmed) {
        td_setup();
        background();
        unsigned tx = discovery();
        event(2, tx, RX(0xef), (uint8_t[8]){2, 0x7e});
        tx = request(0xef, 0xc000);
        if (confirmed)
            pdu(tx, 0xef, (uint8_t[]){0x62, 0xc0, 0, 1}, 4);
        else
            pdu(tx, 0xef, (uint8_t[]){0x7f, 0x22, 0x31}, 3);
        run(confirmed ? VIN_GATEWAY : VIN_NO_ENGINE);
        TEST_ASSERT_EQUAL_INT(2, sent);
        TEST_ASSERT_EQUAL_INT(event_count, event_next);
        /* One 350 ms inventory window and five 1 ms frame events. */
        TEST_ASSERT_EQUAL_INT(355, esp_timer_get_time() / 1000);
        TEST_ASSERT_EQUAL_INT(2, closes);
        TEST_ASSERT_FALSE(held);
    }
}
TEST(a_terminal_identity_negative_advances_but_never_retries_that_operation) {
    background();
    unsigned tx = discovery();
    event(2, tx, RX(16), (uint8_t[8]){2, 0x7e});
    tx = request(16, 0x2600);
    event(2, tx, RX(16), (uint8_t[8]){3, 0x7f, 0x22, 0x31});
    tx = request(16, 0x2500);
    pdu(tx, 16, (uint8_t[]){0x62, 0x25, 0, 1}, 4);
    tx = request(16, 0x2500);
    pdu(tx, 16, (uint8_t[]){0x62, 0x25, 0, 1}, 4);
    terminal_classification();
    vin(16, 0);
    run(VIN_OK);
}
TEST(physical_silence_allows_three_sends_but_partial_transport_never_retries) {
    background();
    unsigned tx = discovery();
    event(2, tx, RX(14), (uint8_t[8]){2, 0x7e});
    request(14, 0x2600);
    request(14, 0x2600);
    request(14, 0x2600);
    run(VIN_NO_ENGINE);
    TEST_ASSERT_EQUAL_INT(4, sent);
    td_setup();
    prefix(16);
    terminal_classification();
    vin(16, 0);
    event_count -= 2; /* First frame only; no complete VIN or retry. */
    run(VIN_INVALID);
    TEST_ASSERT_EQUAL_INT(write_count, sent);
}
TEST(f190_count_padding_and_long_complete_suffix_are_not_vin_characters) {
    const unsigned suffixes[] = {0, 1, 3, 19, 80};
    for (unsigned i = 0; i < sizeof(suffixes) / sizeof(suffixes[0]); ++i) {
        td_setup();
        prefix(16);
        terminal_classification();
        vin(16, suffixes[i]);
        run(VIN_OK);
    }
}
TEST(count_zero_ff_and_reserved_negative_zero_are_distinct) {
    for (unsigned i = 0; i < 3; ++i) {
        td_setup();
        prefix(16);
        terminal_classification();
        unsigned tx = request(16, 0xf190);
        if (i < 2)
            pdu(tx, 16, (uint8_t[]){0x62, 0xf1, 0x90, i ? 255 : 0}, 4);
        else
            event(2, tx, RX(16), (uint8_t[8]){3, 0x7f, 0x22, 0});
        run(i < 2 ? VIN_MISSING : VIN_INVALID);
    }
}
TEST(a_first_frame_with_an_impossible_vin_count_never_gets_flow_control) {
    for (unsigned fault = 0; fault < 2; ++fault) {
        td_setup();
        prefix(16);
        terminal_classification();
        unsigned tx = request(16, 0xf190);
        event(2, tx, RX(16),
              (uint8_t[8]){0x10, 21, 0x62, 0xf1, 0x90, fault ? 21 : 18, '1',
                           'H'});
        run(VIN_INVALID);
        TEST_ASSERT_EQUAL_INT(write_count, sent);
    }
}
TEST(pending_extends_the_same_request_and_first_frame_keeps_that_wait) {
    prefix(16);
    terminal_classification();
    unsigned tx = request(16, 0xf190);
    event(2, tx, RX(16), (uint8_t[8]){3, 0x7f, 0x22, 0x78});
    uint8_t data[21] = {0x62, 0xf1, 0x90, 17};
    memcpy(data + 4, "1HGEJ6622TA000001", 17);
    unsigned first = event_count;
    pdu(tx, 16, data, sizeof(data));
    events[first].delay = 4900;
    run(VIN_OK);
}
TEST(a_clean_pending_timeout_can_retry_the_same_physical_request) {
    prefix(16);
    terminal_classification();
    unsigned tx = request(16, 0xf190);
    event(2, tx, RX(16), (uint8_t[8]){3, 0x7f, 0x22, 0x78});
    vin(16, 0);
    run(VIN_OK);
    TEST_ASSERT(fake_clock_ms() >= 5000);
}
TEST(a_completed_other_service_restores_the_initial_physical_wait) {
    prefix(16);
    terminal_classification();
    unsigned tx = request(16, 0xf190);
    event(2, tx, RX(16), (uint8_t[8]){3, 0x7f, 0x22, 0x78});
    event(2, tx, RX(16), (uint8_t[8]){2, 0x41, 0x13})->delay = 4900;
    uint8_t data[21] = {0x62, 0xf1, 0x90, 17};
    memcpy(data + 4, "1HGEJ6622TA000001", 17);
    unsigned first = event_count;
    pdu(tx, 16, data, sizeof(data));
    events[first].delay = 99;
    run(VIN_OK);
}
TEST(initial_and_segmented_waits_use_different_origins) {
    prefix(16);
    terminal_classification();
    unsigned first = event_count;
    vin(16, 0);
    events[first].delay = 99;
    events[first + 1].delay = 900;
    events[first + 2].delay = 700;
    run(VIN_OK);
}
TEST(a_consecutive_frame_after_the_isotp_gap_limit_discards_the_vin) {
    prefix(16);
    terminal_classification();
    unsigned first = event_count;
    vin(16, 0);
    events[first + 1].delay = 1000;
    run(VIN_INVALID);
}
TEST(
    classification_keeps_collecting_after_a_selected_positive_and_foreign_pending) {
    prefix(16);
    unsigned tx = classification();
    event(2, tx, RX(16), (uint8_t[8]){3, 0x41, 0x13, 0x10});
    event(2, tx, RX(17), (uint8_t[8]){3, 0x7f, 1, 0x78});
    event(2, tx, RX(17), (uint8_t[8]){3, 0x7f, 1, 0x31})->delay = 4900;
    vin(16, 0);
    run(VIN_OK);
}
TEST(classification_terminal_reasons_all_reach_f190_without_changing_source) {
    for (unsigned reason = 0; reason <= 255; ++reason) {
        if (reason == 0x78)
            continue;
        td_setup();
        prefix(16);
        unsigned tx = classification();
        event(2, tx, RX(16), (uint8_t[8]){3, 0x41, 0x13, 0x10});
        event(2, tx, RX(17), (uint8_t[8]){3, 0x7f, 1, (uint8_t)reason});
        vin(16, 0);
        run(VIN_OK);
    }
}

TEST(other_functional_replies_queued_before_fc_belong_to_the_original_request) {
    prefix(16);
    unsigned tx = classification();
    event(2, tx, RX(16), (uint8_t[8]){0x10, 10, 0x41, 0x13, 1});
    unsigned fc = write_frame(TX(16), 8, (uint8_t[8]){0x30});
    event(2, fc, RX(17), (uint8_t[8]){3, 0x41, 0x13, 0})->stale = true;
    event(2, fc, RX(16), (uint8_t[8]){0x21, 2, 3, 4, 5});
    vin(16, 0);
    run(VIN_OK);
}

TEST(selected_consecutive_frames_must_be_newer_than_flow_control) {
    for (unsigned classification_reply = 0; classification_reply < 2;
         ++classification_reply) {
        td_setup();
        prefix(16);
        if (classification_reply) {
            unsigned tx = classification();
            event(2, tx, RX(16), (uint8_t[8]){0x10, 10, 0x41, 0x13, 1});
            unsigned fc = write_frame(TX(16), 8, (uint8_t[8]){0x30});
            event(2, fc, RX(16), (uint8_t[8]){0x21, 2, 3, 4, 5})->stale = true;
        } else {
            terminal_classification();
            unsigned first = event_count;
            vin(16, 0);
            events[first + 1].stale = true;
        }
        run(VIN_CONFLICT);
    }
}

TEST(request_admission_processes_new_background_rx_without_a_wire_retry) {
    prefix(16);
    terminal_classification();
    vin(16, 0);
    pending_tx = 1;
    run(VIN_OK);
    TEST_ASSERT_EQUAL_INT(write_count + 1, admissions);
}

TEST(request_admission_never_overtakes_competing_diagnostic_rx) {
    background();
    discovery();
    pending_tx = 1;
    admission_diagnostic = true;
    run(VIN_CONFLICT);
    TEST_ASSERT_EQUAL_INT(1, admissions);
    TEST_ASSERT_EQUAL_INT(0, sent);
}

TEST(vif_recovery_cancels_can_waits_without_using_another_transport) {
    background();
    discovery();
    abort_at = 100;
    run(VIN_CANCELLED);
    TEST_ASSERT_FALSE(held);
    TEST_ASSERT_EQUAL_INT(1, sent);
}
TEST(
    classification_segmented_reply_and_other_service_keep_the_selected_source) {
    prefix(16);
    unsigned tx = classification();
    pdu(tx, 16, (uint8_t[10]){0x41, 0x13, 0x20}, 10);
    event(2, write_count, RX(17), (uint8_t[8]){2, 0x42, 0x13});
    vin(16, 0);
    run(VIN_OK);
}
TEST(foreign_classification_data_cannot_hide_a_partial_selected_message) {
    prefix(16);
    unsigned tx = classification();
    event(2, tx, RX(17), (uint8_t[8]){3, 0x41, 0x13, 0});
    event(2, tx, RX(16), (uint8_t[8]){0x10, 10, 0x41, 0x13, 1});
    write_frame(TX(16), 8, (uint8_t[8]){0x30});
    run(VIN_INVALID);
}
TEST(wrong_source_did_sequence_and_receive_loss_never_publish) {
    for (unsigned fault = 0; fault < 7; ++fault) {
        td_setup();
        prefix(16);
        terminal_classification();
        unsigned first = event_count;
        vin(16, 0);
        event_t *e = &events[first];
        if (fault == 0)
            e->frame.id = RX(14);
        if (fault == 1)
            e->frame.data[4] ^= 1;
        if (fault == 2)
            events[first + 1].frame.data[0] = 0x22;
        if (fault == 3)
            e->status = BUS_RX_BUFFER_OVERFLOW;
        if (fault == 4)
            e->lost = true;
        if (fault == 5)
            e->stale = true;
        if (fault == 6)
            e->future = true;
        run(fault == 0 || fault >= 5   ? VIN_CONFLICT
            : fault == 3 || fault == 4 ? VIN_IO_ERROR
                                       : VIN_INVALID);
    }
}
TEST(existing_claims_aux_routing_and_other_testers_are_not_replaced) {
    held = true;
    run(VIN_BUSY);
    TEST_ASSERT_EQUAL_INT(0, opens);
    TEST_ASSERT_EQUAL_INT(0, closes);
    td_setup();
    auxiliary = true;
    run(VIN_BUSY);
    TEST_ASSERT_EQUAL_INT(0, opens);
    td_setup();
    foreign = true;
    run(VIN_BUSY);
    TEST_ASSERT_EQUAL_INT(0, closes);
    td_setup();
    event(1, 0, TX(16), (uint8_t[8]){3, 0x22, 0xf1, 0x90});
    run(VIN_CONFLICT);
    TEST_ASSERT_EQUAL_INT(0, sent);
}
TEST(missing_ack_stalled_tx_and_cancelled_wait_are_not_clean_misses) {
    for (unsigned fault = 0; fault < 3; ++fault) {
        td_setup();
        background();
        discovery();
        if (fault == 0)
            fail_tx = 1;
        if (fault == 1)
            stall_tx = 1;
        if (fault == 2) {
            stall_tx = 1;
            cancel_at = 100;
        }
        run(fault == 2 ? VIN_CANCELLED : VIN_IO_ERROR);
        TEST_ASSERT_FALSE(held);
        TEST_ASSERT_EQUAL_INT(fault != 0, tx_cancelled);
    }
}
TEST(failed_open_cleanup_and_final_close_withhold_the_candidate) {
    for (unsigned fault = 0; fault < 4; ++fault) {
        td_setup();
        if (fault < 2) {
            fail_open = 1;
            retained_open = fault == 1;
            run(VIN_IO_ERROR);
            TEST_ASSERT_EQUAL_INT(fault == 1, closes);
        } else {
            prefix(16);
            terminal_classification();
            vin(16, 0);
            if (fault == 2)
                fail_close = 2;
            else
                lose_close = 2;
            run(fault == 2 ? VIN_IO_ERROR : VIN_CANCELLED);
            TEST_ASSERT_EQUAL_INT(fault == 2, held);
        }
    }
}
TEST(repeated_pending_is_bounded_by_the_scan_deadline_and_clock_wrap_is_valid) {
    prefix(16);
    terminal_classification();
    unsigned tx = request(16, 0xf190);
    for (unsigned i = 0; i < 70; ++i)
        event(2, tx, RX(16), (uint8_t[8]){3, 0x7f, 0x22, 0x78})->delay =
            i ? 1000 : 1;
    run(VIN_TIMEOUT);
    TEST_ASSERT_FALSE(held);
    td_setup();
    /* Cross the driver's microsecond rollover during VIN consecutive frames,
     * after discovery has already completed on this same invocation. */
    fake_clock_advance_ms(UINT32_MAX / 1000 - 362);
    prefix(16);
    terminal_classification();
    vin(16, 0);
    run(VIN_OK);
}
