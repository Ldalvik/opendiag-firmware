/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "obd_vin_records.h"

/* Complete checksummed frames from the one engine (10). No data from an
 * earlier invocation or a different ECU can complete a partial record. */
vin_status_t obd_kline_vin_feed(obd_vin_records_t *vin, bool kwp,
                                const uint8_t *frame, size_t length);
