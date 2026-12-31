/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "vin_read.h"

/* Fresh shell claim on the OBD CAN pair. Only NO_ENGINE permits K-Line. */
vin_status_t honda_can_read(const vin_owner_t *owner, vin_result_t *out);
