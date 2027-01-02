/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <string.h>
#include "esp_timer.h"
#include "can_bus.h"
#include "fake_clock.h"
#include "td_test.h"
#include "vin_can_bus.h"

typedef struct {
    unsigned opened, after_tx, delay;
    uint32_t due, status;
    uint32_t tx_offset_us; /* RX time from TX completion, overrides delay. */
    bool scheduled, stale, future, lost;
    struct can_frame frame;
} vc_event_t;

static struct {
    vc_event_t events[160];
    struct can_frame expected[64], sent[64];
    vif_bus_cfg_t config[8];
    unsigned count, next, expected_count, sends, opens, closes;
    unsigned fail_open, fail_close, lose_close, fail_tx, stall_tx, cancel_at,
        abort_at;
    bool held, live, aux, foreign, retained_open, cancelled_tx;
    uint32_t sequence, tx_start, tx_end;
} vc;

void td_setup(void) {
    fake_clock_reset();
    memset(&vc, 0, sizeof(vc));
    vc.live = true;
}

static bool vc_current(uint32_t generation) {
    return vc.live && generation == 12;
}
static bool vc_poll(void *ctx) {
    if (vc.cancel_at && fake_clock_ms() >= vc.cancel_at)
        vc.live = false;
    return vc.live;
}
static const vin_owner_t vc_owner = {
    .generation = 12, .current = vc_current, .poll = vc_poll};

bool can_bus_aux(void) { return vc.aux; }
bool vif_shell_abort_pending(void) {
    return vc.abort_at && fake_clock_ms() >= vc.abort_at;
}
vif_bus_t vif_bus_current(vif_owner_t owner, vif_bus_t bus) {
    TEST_ASSERT_EQUAL_INT(VIF_OWNER_SHELL, owner);
    TEST_ASSERT_EQUAL_INT(VIF_BUS_CAN, bus);
    return vc.held ? VIF_BUS_CAN : VIF_BUS_NONE;
}
bool vif_bus_is_open(vif_owner_t owner, vif_bus_t bus) { return vc.held; }
esp_err_t vif_bus_open(vif_owner_t owner, vif_bus_t bus,
                       const vif_bus_cfg_t *cfg) {
    TEST_ASSERT_EQUAL_INT(VIF_OWNER_SHELL, owner);
    TEST_ASSERT_EQUAL_INT(VIF_BUS_CAN, bus);
    TEST_ASSERT_FALSE(vc.held);
    TEST_ASSERT(vc.opens < sizeof(vc.config) / sizeof(vc.config[0]));
    vc.config[vc.opens++] = *cfg;
    TEST_ASSERT_TRUE(cfg->single_shot);
    TEST_ASSERT_TRUE(cfg->manual_recovery);
    if (vc.foreign)
        return ESP_ERR_INVALID_STATE;
    if (vc.fail_open == vc.opens) {
        vc.held = vc.retained_open;
        return ESP_FAIL;
    }
    vc.held = true;
    vc.sequence = 0;
    return ESP_OK;
}
esp_err_t vif_bus_close(vif_owner_t owner, vif_bus_t bus) {
    TEST_ASSERT_TRUE(vc.held);
    ++vc.closes;
    if (vc.lose_close == vc.closes)
        vc.live = false;
    if (vc.fail_close == vc.closes)
        return ESP_FAIL;
    vc.held = false;
    return ESP_OK;
}
int vif_bus_submit(vif_owner_t owner, vif_bus_t bus, const bus_msg_t *msg,
                   uint32_t flags, uint32_t sequence) {
    TEST_ASSERT_TRUE(vc.held);
    TEST_ASSERT_FALSE(vc.config[vc.opens - 1].listen_only);
    TEST_ASSERT_EQUAL_INT(VIF_OWNER_SHELL, owner);
    TEST_ASSERT_EQUAL_INT(VIF_BUS_CAN, bus);
    TEST_ASSERT_EQUAL_INT(vc.sequence, sequence);
    TEST_ASSERT(vc.sends < vc.expected_count);
    const struct can_frame *expected = &vc.expected[vc.sends];
    TEST_ASSERT_EQUAL_INT(expected->id, msg->id);
    TEST_ASSERT_EQUAL_INT(expected->dlc, msg->len);
    TEST_ASSERT_EQUAL_MEM(expected->data, msg->data, msg->len);
    TEST_ASSERT_EQUAL_INT(BUS_TX_WAIT_DONE |
                              (msg->data[0] >> 4 == 3 ? 0 : BUS_TX_CHECK_RX),
                          flags);
    vc.sent[vc.sends++] = *expected;
    vc.tx_start = (uint32_t)esp_timer_get_time();
    return 0;
}
bool vif_bus_tx_poll(vif_owner_t owner, vif_bus_t bus, bus_tx_result_t *out) {
    if (vc.stall_tx == vc.sends)
        return false;
    fake_clock_advance_ms(1);
    vc.tx_end = (uint32_t)esp_timer_get_time();
    *out = (bus_tx_result_t){
        .complete = true,
        .started = true,
        .ended = true,
        .started_us = vc.tx_start,
        .ended_us = vc.tx_end,
        .status = vc.fail_tx == vc.sends ? BUS_ERR_TX_FAILED : 0};
    return true;
}
void vif_bus_tx_cancel(vif_owner_t owner, vif_bus_t bus) {
    vc.cancelled_tx = true;
}
int vif_bus_tx_wait(vif_owner_t owner, vif_bus_t bus) { return 0; }
int vif_bus_recv(vif_owner_t owner, vif_bus_t bus, bus_msg_t *msg,
                 TickType_t wait) {
    TEST_ASSERT_TRUE(vc.held);
    if (vc.next < vc.count) {
        vc_event_t *event = &vc.events[vc.next];
        if (event->opened == vc.opens && event->after_tx <= vc.sends) {
            if (event->tx_offset_us) {
                /* Timer reads advance only the microsecond clock. Schedule
                 * precise edges on the same clock as the TX timestamp. */
                uint32_t stamp = vc.tx_end + event->tx_offset_us;
                int32_t left =
                    (int32_t)(stamp - (uint32_t)esp_timer_get_time());
                event->due =
                    fake_clock_ms() + (left > 0 ? (left + 999u) / 1000 : 0);
            } else if (!event->scheduled) {
                event->due = fake_clock_ms() + event->delay;
                event->scheduled = true;
            }
            if (event->due <= fake_clock_ms() + wait) {
                if (event->due > fake_clock_ms())
                    fake_clock_advance_ms(event->due - fake_clock_ms());
                ++vc.next;
                TEST_ASSERT(event->frame.dlc <= msg->cap);
                memcpy(msg->data, event->frame.data, event->frame.dlc);
                msg->id = event->frame.id;
                msg->len = event->frame.dlc;
                msg->status = event->status;
                vc.sequence += event->lost ? 2 : 1;
                msg->sequence = vc.sequence;
                msg->timestamp_us = (uint32_t)esp_timer_get_time();
                if (event->tx_offset_us)
                    msg->timestamp_us = vc.tx_end + event->tx_offset_us;
                if (event->stale)
                    msg->timestamp_us = vc.tx_start;
                if (event->future)
                    msg->timestamp_us += 1000;
                return msg->len;
            }
        }
    }
    fake_clock_advance_ms(wait);
    return BUS_ERR_TIMEOUT;
}

static vc_event_t *vc_event(unsigned opened, unsigned tx, uint32_t id,
                            const uint8_t data[8]) {
    TEST_ASSERT(vc.count < sizeof(vc.events) / sizeof(vc.events[0]));
    vc_event_t *event = &vc.events[vc.count++];
    *event = (vc_event_t){.opened = opened,
                          .after_tx = tx,
                          .delay = 1,
                          .frame = {.id = id, .dlc = 8}};
    memcpy(event->frame.data, data, 8);
    return event;
}
static unsigned vc_write(uint32_t id, const uint8_t data[8]) {
    TEST_ASSERT(vc.expected_count <
                sizeof(vc.expected) / sizeof(vc.expected[0]));
    struct can_frame *frame = &vc.expected[vc.expected_count++];
    *frame = (struct can_frame){.id = id, .dlc = 8};
    memcpy(frame->data, data, 8);
    return vc.expected_count;
}
static inline vin_can_observation_t vc_seen(uint32_t rate) {
    return (vin_can_observation_t){.owner = vc_owner,
                                   .deadline = esp_timer_get_time() +
                                               VIN_READ_TIMEOUT_US,
                                   .bitrate = rate};
}
