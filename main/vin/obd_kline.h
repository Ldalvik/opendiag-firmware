/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "vin_read.h"

/* Fresh fast KWP, then a fresh five-baud claim only after a silent wake.
 * Call only after a completed Honda K-Line search returns NO_ENGINE. */
vin_status_t obd_kline_read(const vin_owner_t *owner, vin_result_t *out);
