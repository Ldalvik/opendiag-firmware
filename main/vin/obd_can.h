/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "vin_can_bus.h"

/* One fresh claim at the rate observed by this scan. Only ABSENT permits
 * another protocol; a rejection, invalid field or partial exchange stops. */
vin_status_t obd_can_read(const vin_can_observation_t *seen, vin_result_t *out);
