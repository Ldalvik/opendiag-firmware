/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_lighting_internal.h"

#include <string.h>

enum { RELAY = 0x11, DRIVER = 0x13, PW = 0x30, DDE = 0x35 };

/* U.S. BCANFT and FT_303_02. A zero relay ID denotes a direct-only item. */
static const struct {
    const char *name;
    uint8_t classic, counted, direct_id, relay_id;
} lights[MICU_LIGHTING_COUNT] = {
    [MICU_HEADLIGHT] = {"headlight", 9, 8, 0x1c, 4},
    [MICU_HIGH] = {"high", 12, 11, 0x1d, 5},
    [MICU_PARKING] = {"parking", 13, 12, 0x25, 6},
    [MICU_LEFT] = {"left", 4, 3, 0x0a, 0},
    [MICU_RIGHT] = {"right", 5, 4, 0x0b, 0},
    [MICU_HAZARD] = {"hazard", 6, 5, 0x08, 0},
    [MICU_DRL] = {"drl", 15, 14, 0x1d, 0x0a},
};

micu_light_t micu_light_from_name(const char *name) {
    if (name) {
        for (size_t i = 0; i < MICU_LIGHTING_COUNT; ++i)
            if (!strcmp(name, lights[i].name))
                return (micu_light_t)i;
    }
    return MICU_LIGHTING_COUNT;
}

static bool listed(const micu_result_t *s, uint8_t address) {
    return s->gateway == address || memchr(s->tags, address, s->tag_count);
}

static const micu_identity_t *identity(const micu_result_t *s,
                                       uint8_t address) {
    for (size_t i = 0; i < s->identity_count; ++i) {
        const micu_identity_t *id = &s->identities[i];
        if (id->address == address)
            return id;
    }
    return NULL;
}

static bool usable(const micu_identity_t *id) {
    return id && !id->blank && (!id->configured || id->has_config) &&
           memcmp(id->id, (uint8_t[6]){0}, sizeof id->id) &&
           memcmp(id->id, "\xff\xff\xff\xff\xff\xff", sizeof id->id);
}

static bool complete(const micu_result_t *s) {
    if (!s || !s->roster_complete || s->identity_conflict ||
        !s->identity_count ||
        s->identity_count > sizeof s->identities / sizeof s->identities[0] ||
        s->identities[0].address != s->gateway || !usable(s->identities) ||
        (s->slow && s->gateway != 0x10))
        return false;
    bool root = s->gateway == 0x10 || s->gateway == 0x18;
    if (s->family == MICU_COUNTED)
        return root && s->tag_count <= 31 &&
               (s->identity_count <= 1 + s->tag_count ||
                (s->gateway == 0x18 && listed(s, 0xbc)));
    return s->family == MICU_CLASSIC && s->identity_count <= 9 &&
           s->tag_count == sizeof s->tags &&
           (root || s->gateway == DRIVER || s->gateway == 0x17);
}

const micu_identity_t *micu_lighting_select(const micu_result_t *s,
                                            micu_light_t light,
                                            micu_lighting_route_t *route) {
    if (!route || (unsigned)light >= MICU_LIGHTING_COUNT || !complete(s))
        return NULL;
    bool classic = s->family == MICU_CLASSIC;
    bool drl = light == MICU_DRL;
    bool signal = !lights[light].relay_id;
    uint8_t target = s->gateway;
    if (classic) {
        /* Signals use IsSystemTypeEnabled. The other calls read the raw
         * driver flag and must not substitute another target on a miss. */
        if (listed(s, DRIVER) && !(signal && s->driver_removed))
            target = DRIVER;
        if (!signal &&
            (listed(s, DDE) || (listed(s, PW) && (drl || listed(s, RELAY)))))
            target = RELAY;
    } else if (!signal && identity(s, PW) && identity(s, RELAY)) {
        /* Registration, not the raw tag list, drives the counted map.
         * This also handles BCM prefix expansion and failed child probes. */
        target = RELAY;
    }
    const micu_identity_t *id = identity(s, target);
    if (!usable(id))
        return NULL;
    *route = (micu_lighting_route_t){
        .name = lights[light].name,
        .light = light,
        .item = classic ? lights[light].classic : lights[light].counted,
        .target = target,
        .local_id =
            target == RELAY ? lights[light].relay_id : lights[light].direct_id,
        .min_level = classic ? 0
                     : drl   ? 2
                             : 1,
        .validation_required = classic && drl,
    };
    return id;
}

size_t
micu_lighting_preview(const micu_result_t *scan,
                      micu_lighting_route_t routes[MICU_LIGHTING_COUNT]) {
    if (!routes)
        return 0;
    size_t count = 0;
    for (unsigned i = 0; i < MICU_LIGHTING_COUNT; ++i)
        if (micu_lighting_select(scan, (micu_light_t)i, &routes[count]))
            ++count;
    return count;
}

void micu_lighting_record(const micu_lighting_route_t *route, uint8_t pdu[8]) {
    /* High and direct DRL share the same local ID. Only their records
     * distinguish them. The controller itself generates the blink pattern. */
    bool direct_drl = route->light == MICU_DRL && route->target != RELAY;
    bool turn = route->light == MICU_LEFT || route->light == MICU_RIGHT;
    memset(pdu, 0, 8);
    pdu[0] = 0x30;
    pdu[1] = route->local_id;
    pdu[2] = direct_drl ? 0 : turn ? 5 : 15;
    pdu[3] = direct_drl;
}
