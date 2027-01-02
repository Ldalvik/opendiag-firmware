/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_command.h"

#include <stdio.h>
#include <string.h>
#include "micu_vif.h"

static bool classic_args(int argc, char **argv, micu_classic_profile_t *p) {
    int i = 0;
    if (argc >= 2 && strlen(argv[i]) == 4 &&
        strspn(argv[i], "0123456789") == 4) {
        for (int j = 0; j < 4; ++j)
            p->year = p->year * 10 + (argv[i][j] - '0');
        p->model = argv[i + 1];
        i += 2;
    }
    for (; i < argc; ++i) {
        if (!strcmp(argv[i], "skip-13") && !p->driver_removed)
            p->driver_removed = true;
        else if (!strcmp(argv[i], "skip-14") && !p->assistant_removed)
            p->assistant_removed = true;
        else if (!strcmp(argv[i], "skip-72") && !p->alt_removed)
            p->alt_removed = true;
        else
            return false;
    }
    return true;
}

static void print_bytes(const uint8_t *bytes, size_t len) {
    static const char hex[] = "0123456789ABCDEF";
    /* One write per six-byte ID or roster page. */
    char text[3 * 6 + 1];
    while (len) {
        char *p = text;
        do {
            uint8_t byte = *bytes++;
            *p++ = ' ';
            *p++ = hex[byte >> 4];
            *p++ = hex[byte & 15];
        } while (--len && p < text + sizeof text - 1);
        *p = '\0';
        fputs(text, stdout);
    }
}

static void print_identity(micu_family_t family, const micu_identity_t *id) {
    micu_lookup_t lookup;
    micu_match_t match = micu_lookup(family, id, &lookup);
    printf("ECU %02X", id->address);
    if (match == MICU_PROFILE_REQUIRED) {
        printf(" configured ID unavailable (no vehicle profile)\n");
        return;
    }
    printf("%s ID", id->configured ? " configured" : "");
    if (family == MICU_CLASSIC)
        print_bytes(lookup.key, sizeof lookup.key);
    else
        print_bytes(id->id, sizeof id->id);
    if (id->blank)
        printf(" (blank, unusable)");
    if (!id->configured && id->observed_len < sizeof id->id)
        printf(" (%u bytes received, zero-filled)", (unsigned)id->observed_len);
    if (match == MICU_CLASSIC_CANDIDATE)
        printf(" candidate %s (row %u)", lookup.name, (unsigned)lookup.row);
    else if (match == MICU_VARIANT_SELECTED)
        printf(" variant_selected %s", lookup.name);
    else if (match == MICU_NO_VARIANT)
        printf(" no_variant");
    else if (match == MICU_VID_EXCEPTION)
        printf(" VID service failed");
    printf("\n");
}

static void list_lights(const micu_result_t *scan) {
    micu_lighting_route_t routes[MICU_LIGHTING_COUNT];
    size_t count = micu_lighting_preview(scan, routes);
    if (!count)
        puts("No resolved lighting routes");
    for (size_t i = 0; i < count; ++i) {
        const micu_lighting_route_t *r = &routes[i];
        printf("%s %s %u target %02X local %02X", r->name,
               scan->family == MICU_CLASSIC ? "item" : "key", r->item,
               r->target, r->local_id);
        if (r->min_level)
            printf(" level >= %u", r->min_level);
        if (r->validation_required)
            printf(" validation_required");
        printf("\n");
    }
}

static void run_light(micu_lighting_request_t request) {
    micu_lighting_result_t result;
    micu_status_t status = micu_vif_lighting(request, &result);
    static const char *const states[] = {"skipped", "acknowledged", "rejected",
                                         "uncertain", "failed"};
    if (!strcmp(result.outcome, "access_unconfirmed")) {
        puts("micu withheld: missing current context");
        return;
    }
    const char *stage = result.outcome;
    if (result.start_state != MICU_LIGHT_SKIPPED &&
        result.start_state != MICU_LIGHT_REJECTED)
        stage = "action";
    else if (!strcmp(stage, "not_started"))
        stage = micu_status_name(status);
    const char *tx = result.release_tx == MICU_SENT       ? "sent"
                     : result.release_tx == MICU_TX_ERROR ? "uncertain"
                                                          : "not-sent";
    const char *channel = status == MICU_CLOSE_FAILED ? "close failed"
                          : result.lost               ? "lost"
                          : status == MICU_CANCELLED  ? "cancelled"
                                                      : "closed";
    printf("micu %s gateway=%02X%s target=%02X start=%s release=%s channel=%s "
           "release_tx=%s%s\n",
           stage, result.gateway, result.slow ? "s" : "f", result.route.target,
           states[result.start_state], states[result.release_state], channel,
           tx, result.keepalive_failed ? " keepalive=failed" : "");
}

void micu_command(int argc, char **argv) {
    micu_lighting_request_t q = {0};
    if (argc < 3)
        goto usage;
    bool lighting = !strcmp(argv[1], "lighting");
    int first = lighting ? 4 : 3;
    if (argc < first || (!lighting && strcmp(argv[1], "discover")))
        goto usage;
    int count = argc - first;
    char **args = argv + first;
    if (!strcmp(argv[2], "classic") && classic_args(count, args, &q.classic)) {
        q.family = MICU_CLASSIC;
    } else if (!strcmp(argv[2], "counted") && count <= 1) {
        q.family = MICU_COUNTED;
        if (count) {
            if (strcmp(args[0], "43") && strcmp(args[0], "44") &&
                strcmp(args[0], "45"))
                goto usage;
            q.links = 40 + args[0][1] - '0';
        }
    } else {
        goto usage;
    }
    if (lighting && strcmp(argv[3], "list")) {
        q.light = micu_light_from_name(argv[3]);
        if (q.light == MICU_LIGHTING_COUNT)
            goto usage;
        run_light(q);
        return;
    }

    /* Only the shell task enters this command. Keep its inventory off
     * the console stack and never reuse it across invocations. */
    static micu_result_t scan;
    printf("MICU %s discovery, Ctrl+C to cancel\n", argv[2]);
    micu_status_t status = q.family == MICU_CLASSIC
                               ? micu_vif_discover_classic(&q.classic, &scan)
                               : micu_vif_discover(q.family, q.links, &scan);
    if (status != MICU_OK) {
        printf("MICU scan stopped (%s)\n", micu_status_name(status));
        return;
    }
    printf("Gateway %02X, %s wake, %s roster%s\n", scan.gateway,
           scan.slow ? "five-baud" : "fast",
           scan.roster_complete ? "complete" : "incomplete",
           scan.identity_conflict ? ", conflicting identities" : "");
    if (lighting) {
        list_lights(&scan);
        return;
    }
    printf("Roster");
    print_bytes(scan.tags, scan.tag_count);
    printf("\n");
    for (size_t i = 0; i < scan.identity_count; ++i)
        print_identity(q.family, &scan.identities[i]);
    return;

usage:
    printf("Usage: " MICU_USAGE "\n");
}
