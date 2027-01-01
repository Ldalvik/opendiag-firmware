/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdint.h>
#include "esp_timer.h"

/* A scan lasts less than one wrap of the driver's microsecond clock.
 * Compute the age in 32 bits before recovering the full timestamp. */
static inline int64_t vin_time_at(uint32_t stamp) {
    int64_t now = esp_timer_get_time();
    return now - ((uint32_t)now - stamp);
}
