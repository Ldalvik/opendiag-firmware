/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "micu.h"

/* Synchronous, on the bound shell task. Never replaces an existing claim. */
micu_status_t micu_vif_discover(micu_family_t family, uint8_t link_count,
                                micu_result_t *out);
micu_status_t micu_vif_discover_classic(const micu_classic_profile_t *profile,
                                        micu_result_t *out);
