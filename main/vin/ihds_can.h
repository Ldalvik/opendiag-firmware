/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "vin_read.h"

typedef struct {
    uint8_t readers[4]; /* Physical ECU addresses in Selector priority order. */
    uint8_t count;
    bool gateway;
} ihds_inventory_t;

/* One 500 kbit/s functional group. OK identifies candidate readers only.
 * ABSENT means silence, GATEWAY and UNRESOLVED mean no eligible reader. */
vin_status_t ihds_can_inventory(const vin_owner_t *owner,
                                ihds_inventory_t *out);
