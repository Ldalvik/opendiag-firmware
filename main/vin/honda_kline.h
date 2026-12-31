/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "honda_vin.h"
#include "vin_read.h"

/* Runs on the shell owner task and releases only the claim it acquires. */
vin_status_t honda_kline_read(const vin_owner_t *owner, vin_result_t *out);
