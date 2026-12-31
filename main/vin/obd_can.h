/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "vin_can_bus.h"

/* One fresh claim at the rate observed by this scan. Only ABSENT permits
 * another protocol; a rejection, invalid field or partial exchange stops. */
vin_status_t obd_can_read(const vin_can_observation_t *seen, vin_result_t *out);
/* Separate UDS stage after a clean Mode 09 miss. Functional F190 precedes
 * bounded physical probes. Shares the collector, never the HDS decoder. */
vin_status_t uds_can_read(const vin_can_observation_t *seen, vin_result_t *out);
