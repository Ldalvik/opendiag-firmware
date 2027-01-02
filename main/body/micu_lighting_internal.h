/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "micu_lighting.h"

const micu_identity_t *micu_lighting_select(const micu_result_t *scan,
                                            micu_light_t light,
                                            micu_lighting_route_t *route);
void micu_lighting_record(const micu_lighting_route_t *route, uint8_t pdu[8]);
