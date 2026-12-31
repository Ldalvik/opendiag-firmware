/* SPDX-License-Identifier: GPL-3.0-only */
#include "vin_read.h"

#include "honda_kline.h"

vin_status_t vin_read(const vin_owner_t *owner, vin_result_t *out) {
    return honda_kline_read(owner, out);
}
