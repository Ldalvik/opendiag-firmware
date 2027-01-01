/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdbool.h>
#include "vin.h"

typedef struct {
    uint8_t field[VIN_LENGTH];
    unsigned records;
    bool complete;
} obd_kline_vin_t;

/* Complete checksummed frames from the one engine (10). No data from an
 * earlier invocation or a different ECU can complete a partial record. */
vin_status_t obd_kline_vin_feed(obd_kline_vin_t *vin, bool kwp,
                                const uint8_t *frame, size_t length);
vin_status_t obd_kline_vin_finish(const obd_kline_vin_t *vin,
                                  vin_result_t *out);
