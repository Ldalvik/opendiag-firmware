/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_command.h"

#include <stdio.h>
#include <string.h>
#include "micu_vif.h"

static bool classic_args(int argc, char **argv, micu_classic_profile_t *p) {
    int i = 3;
    if (argc >= 5 && strlen(argv[i]) == 4 &&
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

void micu_command(int argc, char **argv) {
    micu_family_t family;
    micu_classic_profile_t profile = {0};
    uint8_t links = 0;
    if (argc < 3 || strcmp(argv[1], "discover"))
        goto usage;
    if (!strcmp(argv[2], "classic") && classic_args(argc, argv, &profile)) {
        family = MICU_CLASSIC;
    } else if (!strcmp(argv[2], "counted") && argc <= 4) {
        family = MICU_COUNTED;
        if (argc == 4) {
            if (strcmp(argv[3], "43") && strcmp(argv[3], "44") &&
                strcmp(argv[3], "45"))
                goto usage;
            links = 40 + argv[3][1] - '0';
        }
    } else {
        goto usage;
    }

    /* Only the shell task enters this command. Keep its inventory off
     * the console stack and never reuse it across invocations. */
    static micu_result_t scan;
    printf("MICU %s discovery, Ctrl+C to cancel\n", argv[2]);
    micu_status_t status = family == MICU_CLASSIC
                               ? micu_vif_discover_classic(&profile, &scan)
                               : micu_vif_discover(family, links, &scan);
    if (status != MICU_OK) {
        printf("MICU scan stopped (%s)\n", micu_status_name(status));
        return;
    }
    printf("Gateway %02X, %s wake, %s roster%s\n", scan.gateway,
           scan.slow ? "five-baud" : "fast",
           scan.roster_complete ? "complete" : "incomplete",
           scan.identity_conflict ? ", conflicting identities" : "");
    printf("Roster");
    print_bytes(scan.tags, scan.tag_count);
    printf("\n");
    for (size_t i = 0; i < scan.identity_count; ++i)
        print_identity(family, &scan.identities[i]);
    return;

usage:
    printf("Usage: " MICU_USAGE "\n");
}
