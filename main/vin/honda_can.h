/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "vin_can_bus.h"

/* Standalone HDS read, including a fresh 500 kbit/s observation. Only
 * NO_ENGINE permits the coordinator to continue discovery. */
vin_status_t honda_can_read(const vin_owner_t *owner, vin_result_t *out);
/* Same HDS reader on a current 500 kbit/s observation from this scan. */
vin_status_t honda_can_read_observed(const vin_can_observation_t *seen,
                                     vin_result_t *out);
