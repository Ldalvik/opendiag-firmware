/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "can_frame.h"
#include "vif.h"
#include "vin_read.h"

/* One invocation's observation, never retained between commands. The owner
 * and deadline bind subsequent fresh claims to the scan that heard traffic. */
typedef struct {
    vin_owner_t owner;
    int64_t deadline;
    uint32_t bitrate;
} vin_can_observation_t;

typedef struct {
    vin_owner_t owner;
    int64_t deadline;
    uint32_t sequence, rx_us, tx_us;
    bool claimed, cancelled, timed_out;
} vin_can_bus_t;

vin_status_t vin_can_init(vin_can_bus_t *bus, const vin_owner_t *owner,
                          int64_t deadline);
bool vin_can_active(vin_can_bus_t *bus);
vin_status_t vin_can_failure(vin_can_bus_t *bus, vin_status_t status);
vin_status_t vin_can_open(vin_can_bus_t *bus, uint32_t bitrate, bool listen);
vin_status_t vin_can_close(vin_can_bus_t *bus, vin_status_t status);
/* ABSENT is an empty receive window, not permission to change protocols.
 * Checks every receive epoch. Protocol pass filters precede stamp checks
 * where required by the reader (notably classic HDS RAW304). */
vin_status_t vin_can_receive(vin_can_bus_t *bus, bus_msg_t *msg,
                             TickType_t wait, int *received);
vin_status_t vin_can_stamp(vin_can_bus_t *bus, uint32_t timestamp_us);
bool vin_can_diagnostic(uint32_t id);
/* Listen/drain only. OK means observed traffic, ABSENT means quiet. */
vin_status_t vin_can_monitor(vin_can_bus_t *bus, int64_t until);
/* request guards admission against newer RX. Transport control remains
 * inside the existing exchange; each reader owns its response timestamps. */
vin_status_t vin_can_send(vin_can_bus_t *bus, const struct can_frame *frame,
                          bool request);
int64_t vin_can_at(uint32_t past_timestamp_us);
vin_status_t vin_can_observe(const vin_owner_t *owner, bool allow_250,
                             vin_can_observation_t *out);
