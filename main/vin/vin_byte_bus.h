/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "vif.h"
#include "vin_read.h"

/* Generic OBD K-Line and J1850 share one request per active claim. Only
 * cancellation and the deadline survive a close and reopen. */
typedef struct {
    vin_owner_t owner;
    int64_t deadline;
    vif_bus_t bus;
    uint32_t sequence, received;
    bool cancelled, expired;
} vin_byte_bus_t;

vin_status_t vin_byte_init(vin_byte_bus_t *r, const vin_owner_t *owner,
                           vin_result_t *out);
bool vin_byte_current(void *ctx);
vin_status_t vin_byte_status(vin_byte_bus_t *r, vin_status_t status);
vin_status_t vin_byte_open(vin_byte_bus_t *r, vif_bus_t bus,
                           const vif_bus_cfg_t *cfg);
vin_status_t vin_byte_close(vin_byte_bus_t *r, vin_status_t status);
vin_status_t vin_byte_receive(vin_byte_bus_t *r, bus_msg_t *msg,
                              TickType_t wait);
vin_status_t vin_byte_send(vin_byte_bus_t *r, const bus_msg_t *msg,
                           uint32_t flags, uint32_t timeout_us, uint32_t *sent);
