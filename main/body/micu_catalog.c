/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_internal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint8_t key[MICU_PAGE_WIDTH];
    uint16_t row;
    char alias[10];
} classic_entry_t;

typedef struct {
    uint8_t address, count;
    uint16_t start;
    const char *base;
} group_t;

#include "micu_catalog.inc"

static const group_t *group_for(const group_t *groups, size_t count,
                                uint8_t address) {
    for (size_t i = 0; i < count; ++i)
        if (groups[i].address == address)
            return &groups[i];
    return NULL;
}

/* Both tables begin each record with the six comparison bytes. They can
 * include zeros and non-ASCII bytes, so never use string comparisons. */
static int compare_key(const void *key, const void *record) {
    return memcmp(key, record, MICU_PAGE_WIDTH);
}

micu_match_t micu_lookup(micu_family_t family, const micu_identity_t *id,
                         micu_lookup_t *out) {
    *out = (micu_lookup_t){0};
    if (family == MICU_CLASSIC) {
        if (id->configured && !id->has_config)
            return MICU_PROFILE_REQUIRED;
        memcpy(out->key, id->id, sizeof id->id);
        out->key[6] = 0x05;
        const group_t *g = group_for(
            classic_groups, sizeof classic_groups / sizeof classic_groups[0],
            id->address);
        if (!g)
            return MICU_CLASSIC_UNMAPPED;
        const classic_entry_t *entry =
            bsearch(out->key, classic_entries + g->start, g->count,
                    sizeof classic_entries[0], compare_key);
        if (!entry)
            return MICU_CLASSIC_UNMAPPED;
        out->row = entry->row;
        memcpy(out->name, entry->alias, sizeof entry->alias);
        return MICU_CLASSIC_CANDIDATE;
    }

    const group_t *g = group_for(
        variant_groups, sizeof variant_groups / sizeof variant_groups[0],
        id->address);
    if (!g)
        return MICU_PRIMARY_ONLY;
    if (id->vid_service_failed)
        return MICU_VID_EXCEPTION;
    /* P2FULL matches the second local 14 result, independently of the
     * primary ID. A caught no-match leaves the discovery variant empty. */
    const uint8_t *v = id->vid;
    if (!id->has_vid || !bsearch(v, variant_keys + g->start, g->count,
                                 sizeof variant_keys[0], compare_key)) {
        out->code = 0xd059;
        out->vendor = 2000;
        return MICU_NO_VARIANT;
    }
    snprintf(out->name, sizeof out->name, "EV_A_%02X%02X%02X%02X%02X%02X_BV_%s",
             v[0], v[1], v[2], v[3], v[4], v[5], g->base);
    return MICU_VARIANT_SELECTED;
}
