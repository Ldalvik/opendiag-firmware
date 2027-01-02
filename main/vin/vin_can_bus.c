/* SPDX-License-Identifier: GPL-3.0-only */
#include "vin_can_bus.h"

#include <string.h>
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_bus.h"
#include "vin_time.h"

#define OWNER VIF_OWNER_SHELL
#define BUS VIF_BUS_CAN

static bool current(vin_can_bus_t *s) {
    if (!s->cancelled) {
        s->timed_out = esp_timer_get_time() >= s->deadline;
        s->cancelled = s->timed_out || vif_shell_abort_pending() ||
                       !s->owner.current(s->owner.generation) ||
                       !s->owner.poll(s->owner.ctx);
    }
    return !s->cancelled;
}

vin_status_t vin_can_init(vin_can_bus_t *s, const vin_owner_t *owner,
                          int64_t deadline) {
    if (!s)
        return VIN_INVALID;
    memset(s, 0, sizeof(*s));
    if (!owner || !owner->current || !owner->poll)
        return VIN_INVALID;
    s->owner = *owner;
    s->deadline = deadline;
    return VIN_OK;
}

static bool vin_can_active(vin_can_bus_t *s) {
    return current(s) && !can_bus_aux() && vif_bus_is_open(OWNER, BUS);
}

static vin_status_t vin_can_failure(vin_can_bus_t *s, vin_status_t status) {
    if (!current(s))
        return s->timed_out ? VIN_TIMEOUT : VIN_CANCELLED;
    return can_bus_aux() ? VIN_CANCELLED : status;
}

int64_t vin_can_at(uint32_t stamp) { return vin_time_at(stamp); }

vin_status_t vin_can_close(vin_can_bus_t *s, vin_status_t status) {
    if (s->claimed) {
        if (vif_bus_current(OWNER, BUS) != BUS)
            return vin_can_failure(s, VIN_IO_ERROR);
        if (vif_bus_close(OWNER, BUS) != ESP_OK)
            return vin_can_failure(s, VIN_IO_ERROR);
        s->claimed = false;
    }
    return vin_can_failure(s, status);
}

vin_status_t vin_can_open(vin_can_bus_t *s, uint32_t bitrate, bool listen) {
    if (!current(s))
        return vin_can_failure(s, VIN_CANCELLED);
    if (can_bus_aux() || vif_bus_current(OWNER, BUS) != VIF_BUS_NONE)
        return VIN_BUSY;
    const vif_bus_cfg_t cfg = {.bitrate = bitrate,
                               .manual_recovery = true,
                               .listen_only = listen,
                               .single_shot = true};
    s->sequence = 0;
    s->rx_us = (uint32_t)esp_timer_get_time();
    esp_err_t error = vif_bus_open(OWNER, BUS, &cfg);
    if (error == ESP_OK) {
        s->claimed = true;
        return VIN_OK;
    }
    /* Only this open could have created a retained shell reservation. */
    s->claimed = vif_bus_current(OWNER, BUS) == BUS;
    return vin_can_close(s, error == ESP_ERR_INVALID_STATE && !s->claimed
                                ? VIN_BUSY
                                : VIN_IO_ERROR);
}

bool vin_can_diagnostic(uint32_t id) {
    uint32_t address = id & CAN_EFF_MASK;
    if (!(id & CAN_EFF_FLAG))
        return address >= 0x7df && address <= 0x7ef;
    return (address & 0x1fff0000u) == 0x18da0000u ||
           (address & 0x1fff0000u) == 0x18db0000u;
}

static vin_status_t receive_once(vin_can_bus_t *s, bus_msg_t *msg,
                                 TickType_t wait, int *received) {
    int n = vif_bus_recv(OWNER, BUS, msg, wait);
    if (n == BUS_ERR_TIMEOUT)
        return VIN_ABSENT;
    if (n < 0 || msg->status || msg->sequence != s->sequence + 1)
        return VIN_IO_ERROR;
    s->sequence = msg->sequence;
    *received = n;
    return VIN_OK;
}

vin_status_t vin_can_receive_until(vin_can_bus_t *s, bus_msg_t *msg,
                                   int64_t until, int *received) {
    for (;;) {
        if (!vin_can_active(s))
            return vin_can_failure(s, VIN_IO_ERROR);
        int64_t now = esp_timer_get_time();
        if (now > until + 20000)
            return VIN_IO_ERROR;
        bool drain = now >= until;
        vin_status_t status = receive_once(s, msg, drain ? 0 : 1, received);
        if (status != VIN_ABSENT || drain)
            return status;
    }
}

vin_status_t vin_can_stamp(vin_can_bus_t *s, uint32_t stamp) {
    if ((int32_t)(stamp - s->rx_us) < 0 ||
        (int32_t)((uint32_t)esp_timer_get_time() - stamp) < 0)
        return VIN_CONFLICT;
    s->rx_us = stamp;
    return VIN_OK;
}

vin_status_t vin_can_monitor(vin_can_bus_t *s, int64_t until) {
    bool traffic = false;
    for (unsigned drained = 0; drained < 4096;) {
        if (!vin_can_active(s))
            return vin_can_failure(s, VIN_IO_ERROR);
        int64_t now = esp_timer_get_time();
        if (now > until + 20000)
            return VIN_IO_ERROR;
        bool drain = now >= until || traffic;
        uint8_t data[8];
        bus_msg_t msg;
        bus_msg_init(&msg, data, sizeof(data));
        int n = 0;
        vin_status_t status = receive_once(s, &msg, drain ? 0 : 1, &n);
        if (status == VIN_ABSENT) {
            if (drain)
                return traffic ? VIN_OK : VIN_ABSENT;
            continue;
        }
        if (status != VIN_OK)
            return status;
        ++drained;
        status = vin_can_stamp(s, msg.timestamp_us);
        if (status != VIN_OK)
            return status;
        if (n != msg.len || n > 8 || (msg.id & CAN_RTR_FLAG)) {
            if (!vin_can_diagnostic(msg.id))
                continue;
            return VIN_INVALID;
        }
        if (vin_can_diagnostic(msg.id))
            return VIN_CONFLICT;
        uint32_t mask = (msg.id & CAN_EFF_FLAG) ? CAN_EFF_MASK : CAN_SFF_MASK;
        if (msg.len && !(msg.id & ~(mask | CAN_EFF_FLAG)))
            traffic = true;
    }
    return VIN_IO_ERROR;
}

vin_status_t vin_can_send(vin_can_bus_t *s, const struct can_frame *frame,
                          bool request) {
    bus_msg_t msg;
    bus_msg_tx(&msg, frame->data, frame->dlc, frame->id);
    int64_t start = esp_timer_get_time();
    while (vin_can_active(s) && esp_timer_get_time() - start < 250000) {
        /* FC stays inside an exchange, where other functional replies may
         * be queued. Only a new service request drains and guards admission. */
        if (request) {
            vin_status_t status = vin_can_monitor(s, esp_timer_get_time());
            if (status != VIN_ABSENT && status != VIN_OK)
                return status;
        }
        uint32_t flags = BUS_TX_WAIT_DONE | (request ? BUS_TX_CHECK_RX : 0);
        if (vif_bus_submit(OWNER, BUS, &msg, flags, s->sequence))
            return VIN_IO_ERROR;
        bool retry_admission = false;
        while (vin_can_active(s) && esp_timer_get_time() - start < 250000) {
            bus_tx_result_t tx;
            if (!vif_bus_tx_poll(OWNER, BUS, &tx) || !tx.complete) {
                vTaskDelay(1);
                continue;
            }
            if (request && tx.status == BUS_ERR_RX_PENDING && !tx.started &&
                !tx.ended) {
                retry_admission = true;
                break; /* No wire attempt and no diagnostic retry consumed. */
            }
            if (tx.status || !tx.started || !tx.ended)
                return VIN_IO_ERROR;
            if ((int32_t)(tx.started_us - (uint32_t)start) < 0 ||
                (int32_t)(tx.ended_us - tx.started_us) < 0 ||
                (int32_t)((uint32_t)esp_timer_get_time() - tx.ended_us) < 0)
                return VIN_CONFLICT;
            s->tx_us = tx.ended_us;
            return VIN_OK;
        }
        if (!retry_admission)
            break;
    }
    vif_bus_tx_cancel(OWNER, BUS);
    vif_bus_tx_wait(OWNER, BUS);
    return vin_can_failure(s, VIN_IO_ERROR);
}

vin_status_t vin_can_observe(const vin_owner_t *owner, bool allow_250,
                             vin_can_observation_t *out) {
    if (!out)
        return VIN_INVALID;
    memset(out, 0, sizeof(*out));
    vin_can_bus_t bus;
    vin_status_t status =
        vin_can_init(&bus, owner, esp_timer_get_time() + VIN_READ_TIMEOUT_US);
    if (status != VIN_OK)
        return status;
    for (uint32_t rate = 500000; rate >= (allow_250 ? 250000u : 500000u);
         rate /= 2) {
        status = vin_can_open(&bus, rate, true);
        if (status != VIN_OK)
            return status;
        status = vin_can_monitor(&bus, esp_timer_get_time() + 350000);
        status = vin_can_close(&bus, status);
        if (status == VIN_ABSENT)
            continue;
        if (status == VIN_OK)
            *out = (vin_can_observation_t){
                .owner = *owner, .deadline = bus.deadline, .bitrate = rate};
        return status;
    }
    return VIN_ABSENT;
}
