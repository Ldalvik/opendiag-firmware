/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_internal.h"

#include <string.h>

_Static_assert(sizeof(((micu_result_t *)0)->tags) == 6 * MICU_PAGE_WIDTH,
               "Classic roster must hold pages 02 through 07");
_Static_assert(sizeof(((micu_identity_t *)0)->id) == MICU_PAGE_WIDTH &&
                   sizeof(((micu_identity_t *)0)->vid) == MICU_PAGE_WIDTH,
               "Each identity read fills one page");

/* Resolve the HDS model key once, before opening the bus. All configured
 * identities in this scan share the same CreateEcuId model byte. */
bool micu_prepare_classic(micu_session_t *s) {
    const micu_classic_profile_t *profile = s->classic;
    if (!profile->year && !profile->model)
        return true;
    if (profile->year < 2003 || profile->year > 2010 || !profile->model)
        return false;
    static const struct {
        char name[sizeof "ACCORD_HYBRID"];
        uint8_t code;
    } models[] = {
        {"ACCORD", 0x01},     {"ACCORD_DIESEL", 0x02}, {"ACCORD_HYBRID", 0x4c},
        {"ACCORD_V6", 0x03},  {"ACURA_3.2TL", 0x0c},   {"ACURA_3.5RL", 0x0d},
        {"ACURA_TL", 0x4a},   {"ACURA_TSX", 0x11},     {"INSPIRE", 0x25},
        {"LAGREAT", 0x2a},    {"LEGEND", 0x2b},        {"ODYSSEY", 0x33},
        {"ODYSSEY_V6", 0x34},
    };
    for (size_t i = 0; i < sizeof models / sizeof models[0]; ++i) {
        if (!strcmp(profile->model, models[i].name)) {
            s->model_code = models[i].code;
            return true;
        }
    }
    return false;
}

/* The gateway and most counted children perform a variant lookup. These
 * children stop after the primary read, even when it succeeds. */
static bool needs_variant(uint8_t address) {
    static const uint8_t primary_only[] = {
        0x35, 0x57, 0x60, 0x71, 0x73, 0x7f, 0x90, 0x94,
        0x96, 0x9c, 0x9f, 0xa3, 0xa7, 0xaf, 0xb6, 0xc0,
    };
    return !memchr(primary_only, address, sizeof primary_only);
}

static micu_status_t read_primary(micu_session_t *s, micu_identity_t *id) {
    const micu_result_t *r = &s->result;
    bool classic = r->family == MICU_CLASSIC;
    /* BE passes the gateway's configured flag to every child. After
     * gateway fallback no child 14 reads take place, even without a model. */
    if (classic && r->identity_count && r->identities[0].configured) {
        id->configured = true;
        id->has_config = r->identities[0].has_config;
        memcpy(id->id, r->identities[0].id, sizeof id->id);
        return MICU_OK;
    }
    micu_status_t status =
        micu_read(s, id->address, MICU_ID_LOCAL, id->id, &id->observed_len);
    if (classic && status == MICU_REJECTED) {
        id->configured = true;
        if (s->model_code) {
            id->has_config = true;
            id->id[0] = (uint8_t)(s->classic->year - 2000);
            id->id[3] = s->model_code;
        }
        return MICU_OK;
    }
    if (status != MICU_OK)
        return status;
    /* Only compare adjacent observed bytes. A short all-FF ID is blank
     * even though the fresh classic ALLOC buffer has a zero-filled tail. */
    id->blank = (id->id[0] == 0 || id->id[0] == 0xff) &&
                !memcmp(id->id, id->id + 1, id->observed_len - 1);
    return MICU_OK;
}

micu_status_t micu_identity(micu_session_t *s, uint8_t address, uint8_t *slot) {
    micu_result_t *r = &s->result;
    micu_identity_t id = {.address = address};
    micu_status_t status = read_primary(s, &id);
    if (status != MICU_OK)
        return status;
    if (r->family == MICU_COUNTED && needs_variant(address)) {
        /* The variant lookup makes a second request with identical bytes.
         * A completed negative here leaves the primary identity intact and
         * cannot trigger slow recovery. */
        status = micu_read(s, address, MICU_ID_LOCAL, id.vid, NULL);
        if (status != MICU_OK && status != MICU_REJECTED)
            return status;
        id.has_vid = status == MICU_OK;
        id.vid_service_failed = s->service_failed;
    }

    /* Only counted children can repeat. A nonzero slot names the first
     * success, never permission to skip the next physical probe. */
    if (slot && *slot) {
        micu_identity_t *first = &r->identities[*slot - 1];
        if (memcmp(first->id, id.id, sizeof id.id))
            r->identity_conflict = true;
        else if (!first->has_vid && id.has_vid)
            *first = id;
        return MICU_OK;
    }
    if (r->identity_count >= sizeof r->identities / sizeof r->identities[0])
        return MICU_BAD_ROSTER;
    r->identities[r->identity_count++] = id;
    if (slot)
        *slot = r->identity_count;
    return MICU_OK;
}

static micu_status_t classic_roster(micu_session_t *s) {
    micu_result_t *r = &s->result;
    /* Discard page 01. Each subsequent page has six pre-cleared slots,
     * even after a short upload or a completed rejection. */
    bool complete = true;
    for (uint8_t page = 1; page <= 7; ++page) {
        uint8_t *tags =
            page == 1 ? NULL : r->tags + (page - 2) * MICU_PAGE_WIDTH;
        uint8_t len = 0;
        micu_status_t status = micu_read(s, r->gateway, page, tags, &len);
        if (status != MICU_OK && status != MICU_REJECTED)
            return status;
        if (page > 1 && len < MICU_PAGE_WIDTH)
            complete = false;
    }
    r->tag_count = sizeof r->tags;
    micu_status_t status = micu_identity(s, r->gateway, NULL);
    if (status != MICU_OK)
        return status;

    /* Classic tests membership once per role, independently of slot order. */
    static const uint8_t order[] = {0x13, 0x14, 0x11, 0x30,
                                    0x35, 0x12, 0x74, 0x72};
    for (size_t i = 0; i < sizeof order; ++i) {
        uint8_t child = order[i];
        if (child == r->gateway || !memchr(r->tags, child, r->tag_count))
            continue;
        const micu_classic_profile_t *p = s->classic;
        if (p && ((child == 0x13 && p->driver_removed) ||
                  (child == 0x14 && p->assistant_removed) ||
                  (child == 0x72 && p->alt_removed)))
            continue;
        status = micu_identity(s, child, NULL);
        if (status != MICU_OK)
            return status;
    }
    r->roster_complete = complete;
    return MICU_OK;
}

static micu_status_t counted_children(micu_session_t *s) {
    const micu_result_t *r = &s->result;
    /* HDS compares the two hex digits against each link name in lexical
     * order. BC matches the common prefix of every BCM child as well. */
    static const uint8_t links[] = {
        0x11, 0x12, 0x2f, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x39, 0x3b, 0x3f,
        0x51, 0x57, 0x60, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x7a,
        0x7b, 0x7d, 0x7e, 0x7f, 0x90, 0x91, 0x94, 0x95, 0x96, 0x9a, 0x9c, 0x9f,
        0xa2, 0xa3, 0xa7, 0xac, 0xae, 0xaf, 0xb6, 0xb8, 0xc0,
    };
    _Static_assert(
        sizeof links + 1 <= sizeof r->identities / sizeof r->identities[0],
        "Counted discovery needs space for the gateway and all children");

    /* Without a project, require the same matches on all three profiles
     * before issuing any child reads. */
    if (!s->link_count &&
        (memchr(r->tags, 0x2f, r->tag_count) ||
         memchr(r->tags, 0x60, r->tag_count) ||
         (r->gateway == 0x18 && memchr(r->tags, 0xbc, r->tag_count))))
        return MICU_BAD_ROSTER;

    uint8_t slots[sizeof links] = {0};
    for (size_t i = 0; i < r->tag_count; ++i) {
        uint8_t tag = r->tags[i];
        bool all = r->gateway == 0x18 && tag == 0xbc;
        const uint8_t *link = all ? links : memchr(links, tag, sizeof links);
        if (!link)
            continue;
        const uint8_t *end = all ? links + sizeof links : link + 1;
        for (; link < end; ++link) {
            if ((*link == 0x60 && s->link_count < 44) ||
                (*link == 0x2f && s->link_count < 45))
                continue;
            micu_status_t status =
                micu_identity(s, *link, &slots[link - links]);
            if (status != MICU_OK && status != MICU_REJECTED)
                return status;
        }
    }
    return MICU_OK;
}

static micu_status_t counted_roster(micu_session_t *s) {
    micu_result_t *r = &s->result;
    micu_status_t status = micu_read(s, r->gateway, 1, r->tags, NULL);
    if (status != MICU_OK)
        return status == MICU_REJECTED ? MICU_BAD_ROSTER : status;

    /* Page 02 replaces the count. Only the first tag on page 07 is mapped.
     * Discard the entire list if any requested page is missing. */
    size_t count = r->tags[0], used = 0;
    for (uint8_t page = 2; page <= 7 && used < count; ++page) {
        status = micu_read(s, r->gateway, page, r->tags + used, NULL);
        if (status == MICU_REJECTED)
            break;
        if (status != MICU_OK)
            return status;
        used += page == 7 ? 1 : MICU_PAGE_WIDTH;
    }
    if (used < count) {
        memset(r->tags, 0, sizeof r->tags);
        return MICU_OK;
    }
    memset(r->tags + count, 0, sizeof r->tags - count);
    r->tag_count = count;

    status = counted_children(s);
    r->roster_complete = status == MICU_OK;
    return status;
}

micu_status_t micu_roster(micu_session_t *s) {
    return s->result.family == MICU_CLASSIC ? classic_roster(s)
                                            : counted_roster(s);
}
