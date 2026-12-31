/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdbool.h>
#include "vin.h"

typedef struct {
    uint32_t generation;
    bool (*current)(uint32_t generation);
    bool (*poll)(void *ctx);
    void *ctx;
} vin_owner_t;

/* Shell-owner entry point for automatic discovery. Protocol selection stays
 * in the VIN module; the caller supplies only its lifetime and cancellation. */
vin_status_t vin_read(const vin_owner_t *owner, vin_result_t *out);
