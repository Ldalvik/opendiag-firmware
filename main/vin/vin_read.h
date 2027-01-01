/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdbool.h>
#include "vin.h"

enum { VIN_READ_TIMEOUT_US = 60000000 };

typedef struct {
    uint32_t generation;
    bool (*current)(uint32_t generation);
    bool (*poll)(void *ctx);
    void *ctx;
} vin_owner_t;

/* Observed CAN uses HDS, Mode 09 and UDS as eligible. Quiet CAN permits
 * passive J1850 discovery. Only a clean miss can reach Honda then generic
 * K-Line. No VIN is published before clean close and a final owner check. */
vin_status_t vin_read(const vin_owner_t *owner, vin_result_t *out);
