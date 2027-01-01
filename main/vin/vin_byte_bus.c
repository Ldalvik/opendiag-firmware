/* SPDX-License-Identifier: GPL-3.0-only */
#include "vin_byte_bus.h"

#include "freertos/task.h"
#include "esp_timer.h"

#define OWNER VIF_OWNER_SHELL

vin_status_t vin_byte_init(vin_byte_bus_t *r, const vin_owner_t *owner,
                           vin_result_t *out) {
    if (out)
        *out = (vin_result_t){0};
    if (!r || !owner || !owner->current || !owner->poll || !out)
        return VIN_INVALID;
    *r = (vin_byte_bus_t){.owner = *owner,
                          .deadline =
                              esp_timer_get_time() + VIN_READ_TIMEOUT_US};
    return VIN_OK;
}

bool vin_byte_current(void *ctx) {
    vin_byte_bus_t *r = ctx;
    if (!r->cancelled) {
        r->expired = esp_timer_get_time() >= r->deadline;
        r->cancelled = r->expired || vif_shell_abort_pending() ||
                       !r->owner.current(r->owner.generation) ||
                       !r->owner.poll(r->owner.ctx);
    }
    return !r->cancelled;
}

vin_status_t vin_byte_status(vin_byte_bus_t *r, vin_status_t status) {
    if (!vin_byte_current(r))
        return r->expired ? VIN_TIMEOUT : VIN_CANCELLED;
    return status;
}

vin_status_t vin_byte_open(vin_byte_bus_t *r, vif_bus_t bus,
                           const vif_bus_cfg_t *cfg) {
    if (!vin_byte_current(r))
        return vin_byte_status(r, VIN_CANCELLED);
    if (vif_bus_current(OWNER, bus) != VIF_BUS_NONE)
        return VIN_BUSY;
    r->bus = bus;
    r->sequence = 0;
    r->received = (uint32_t)esp_timer_get_time();
    esp_err_t opened = vif_bus_open(OWNER, bus, cfg);
    if (opened != ESP_OK) {
        /* A failed driver teardown can leave this open's reservation held. */
        if (vif_bus_current(OWNER, bus) == bus) {
            vif_bus_close(OWNER, bus);
            return vin_byte_status(r, VIN_IO_ERROR);
        }
        return vin_byte_status(
            r, opened == ESP_ERR_INVALID_STATE ? VIN_BUSY : VIN_IO_ERROR);
    }
    return VIN_OK;
}

vin_status_t vin_byte_close(vin_byte_bus_t *r, vin_status_t status) {
    if (!vif_bus_is_open(OWNER, r->bus))
        status = VIN_IO_ERROR;
    if (vif_bus_current(OWNER, r->bus) != r->bus ||
        vif_bus_close(OWNER, r->bus) != ESP_OK)
        status = VIN_IO_ERROR;
    return vin_byte_status(r, status);
}

vin_status_t vin_byte_receive(vin_byte_bus_t *r, bus_msg_t *msg,
                              TickType_t wait) {
    int n = vif_bus_recv(OWNER, r->bus, msg, wait);
    if (n == BUS_ERR_TIMEOUT)
        return VIN_ABSENT;
    if (n <= 0 || n != msg->len || (size_t)n > msg->cap || msg->status ||
        msg->sequence != r->sequence + 1)
        return VIN_IO_ERROR;
    if ((int32_t)(msg->timestamp_us - r->received) < 0 ||
        (int32_t)((uint32_t)esp_timer_get_time() - msg->timestamp_us) < 0)
        return VIN_CONFLICT;
    r->sequence = msg->sequence;
    r->received = msg->timestamp_us;
    return VIN_OK;
}

vin_status_t vin_byte_send(vin_byte_bus_t *r, const bus_msg_t *msg,
                           uint32_t flags, uint32_t timeout_us,
                           uint32_t *sent) {
    if (!vin_byte_current(r))
        return vin_byte_status(r, VIN_CANCELLED);
    int64_t begin = esp_timer_get_time();
    int rc = vif_bus_submit(OWNER, r->bus, msg, BUS_TX_CHECK_RX | flags,
                            r->sequence);
    if (rc)
        return rc == BUS_ERR_RX_PENDING ? VIN_CONFLICT : VIN_IO_ERROR;
    while (vin_byte_current(r) && esp_timer_get_time() - begin < timeout_us) {
        bus_tx_result_t tx;
        if (vif_bus_tx_poll(OWNER, r->bus, &tx) && tx.complete) {
            if (tx.status == BUS_ERR_RX_PENDING)
                return VIN_CONFLICT;
            if (tx.status || !tx.started || !tx.ended)
                return VIN_IO_ERROR;
            if ((int32_t)(tx.started_us - (uint32_t)begin) < 0 ||
                (int32_t)(tx.ended_us - tx.started_us) < 0 ||
                (int32_t)((uint32_t)esp_timer_get_time() - tx.ended_us) < 0)
                return VIN_CONFLICT;
            *sent = tx.ended_us;
            return VIN_OK;
        }
        vTaskDelay(1);
    }
    vif_bus_tx_cancel(OWNER, r->bus);
    vif_bus_tx_wait(OWNER, r->bus);
    return vin_byte_status(r, VIN_IO_ERROR);
}
