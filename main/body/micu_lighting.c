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

typedef struct {
    uint8_t normal, signals, drl;
    bool classic;
} targets_t;

/* Resolve all three call paths once. BCANFT chooses its arguments from
 * the raw roles before the writer, independently of a tblEcu alias. */
static inline targets_t targets(const micu_result_t *s, bool signals_only) {
    uint8_t g = s->gateway;
    bool classic = s->family == MICU_CLASSIC;
    uint8_t direct = classic && listed(s, DRIVER) ? DRIVER : g;
    targets_t t = {.classic = classic,
                   .signals = s->driver_removed ? g : direct};
    if (signals_only)
        return t;
    if (classic) {
        bool dde = listed(s, DDE), pw = listed(s, PW);
        /* Only the signals check for a removed driver. 87EB needs PW
         * alone where 8BA3 requires both PW and RELAY. */
        t.normal = dde || (pw && listed(s, RELAY)) ? RELAY : direct;
        t.drl = dde || pw ? RELAY : direct;
        return t;
    }
    /* Counted uses successful registrations, including BCM prefix
     * expansion. A failed child probe contributes no role. */
    bool pw = false, relay = false;
    for (size_t i = 1; i < s->identity_count && !(pw && relay); ++i) {
        uint8_t a = s->identities[i].address;
        pw |= a == PW;
        relay |= a == RELAY;
    }
    t.normal = t.drl = pw && relay ? RELAY : g;
    return t;
}

static void describe(micu_lighting_route_t *route, micu_light_t light,
                     targets_t t) {
    bool drl = light == MICU_DRL;
    uint8_t a = drl ? t.drl : lights[light].relay_id ? t.normal : t.signals;
    *route = (micu_lighting_route_t){
        .name = lights[light].name,
        .light = light,
        .item = t.classic ? lights[light].classic : lights[light].counted,
        .target = a,
        .local_id =
            a == RELAY ? lights[light].relay_id : lights[light].direct_id,
        .min_level = t.classic ? 0
                     : drl     ? 2
                               : 1,
        .validation_required = t.classic && drl,
    };
}

bool micu_lighting_select(const micu_result_t *s, micu_light_t light,
                          micu_lighting_route_t *route) {
    if (!route || (unsigned)light >= MICU_LIGHTING_COUNT || !complete(s))
        return false;
    describe(route, light, targets(s, !lights[light].relay_id));
    return true;
}

size_t
micu_lighting_preview(const micu_result_t *s,
                      micu_lighting_route_t routes[MICU_LIGHTING_COUNT]) {
    if (!routes || !complete(s))
        return 0;
    targets_t t = targets(s, false);
    for (unsigned i = 0; i < MICU_LIGHTING_COUNT; ++i)
        describe(&routes[i], (micu_light_t)i, t);
    return MICU_LIGHTING_COUNT;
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
