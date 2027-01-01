/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdbool.h>
#include "vin.h"

/* One responder per assembly. The caller checks the bus header and checksum
 * before passing the Mode 09 payload here. Only KWP allows a single long VIN.
 */
typedef struct {
    uint8_t field[VIN_LENGTH];
    uint8_t records;
    bool complete;
} obd_vin_records_t;

vin_status_t obd_vin_record(obd_vin_records_t *vin, bool kwp,
                            const uint8_t *pdu, size_t length);
vin_status_t obd_vin_finish(const obd_vin_records_t *vin, vin_result_t *out);
