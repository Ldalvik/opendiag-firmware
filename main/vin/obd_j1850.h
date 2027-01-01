/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "vin_read.h"

/* Only after both CAN rates are quiet. Listen on PWM then VPW, and
 * query at most one modulation on a fresh shell claim. */
vin_status_t obd_j1850_read(const vin_owner_t *owner, vin_result_t *out);
