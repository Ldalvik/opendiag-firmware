/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "micu.h"

typedef enum {
    MICU_HEADLIGHT,
    MICU_HIGH,
    MICU_PARKING,
    MICU_LEFT,
    MICU_RIGHT,
    MICU_HAZARD,
    MICU_DRL,
    MICU_LIGHTING_COUNT,
} micu_light_t;

typedef struct {
    const char *name;
    micu_light_t light;
    uint8_t item; /* BCANFT item or FT_303_02 menu key. */
    uint8_t target, local_id;
    uint8_t min_level; /* Counted menu level. Classic has no numeric gate. */
    bool validation_required;
} micu_lighting_route_t;

typedef struct {
    micu_family_t family;
    micu_classic_profile_t classic;
    uint8_t links;
    micu_light_t light;
    uint8_t level;
    bool validated;
} micu_lighting_request_t;

typedef enum {
    MICU_LIGHT_SKIPPED,
    MICU_LIGHT_ACK,
    MICU_LIGHT_REJECTED,
    MICU_LIGHT_UNCERTAIN,
    MICU_LIGHT_FAILED,
} micu_light_status_t;

typedef struct {
    micu_lighting_route_t route;
    micu_lookup_t binding;
    const char *outcome, *release;
    uint8_t gateway, nrc, release_nrc;
    bool slow, lost, keepalive_failed;
    /* Wire results are independent of the HDS dialog and service states. */
    micu_light_status_t start_state, release_state;
    micu_tx_t release_tx;
} micu_lighting_result_t;

/* A zero deadline starts the testing dialog. Otherwise watch for extra
 * replies through the TX-relative deadline. Only a clean WINDOW_END
 * can confirm the first result. Maintenance never resets that clock. */
typedef micu_rx_t (*micu_lighting_wait_t)(void *ctx,
                                          const micu_lighting_route_t *route,
                                          uint32_t deadline_us,
                                          uint32_t idle_ms,
                                          micu_frame_t *frame);

micu_light_t micu_light_from_name(const char *name);
micu_status_t micu_lighting_run(const micu_lighting_request_t *request,
                                const micu_io_t *io, micu_lighting_wait_t wait,
                                micu_lighting_result_t *result);

/* U.S. candidates from one completed discovery. Classic uses roster roles,
 * counted uses registered links. Neither confirms fitment or access. */
size_t micu_lighting_preview(const micu_result_t *scan,
                             micu_lighting_route_t routes[MICU_LIGHTING_COUNT]);
