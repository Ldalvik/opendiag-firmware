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

/* Shell-owner entry point for one fresh CAN -> eligible K-Line discovery.
 * Protocol selection stays here; the caller supplies lifetime/cancellation.
 * No result is published before clean close and a final owner check. */
vin_status_t vin_read(const vin_owner_t *owner, vin_result_t *out);
