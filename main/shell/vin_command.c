/* SPDX-License-Identifier: GPL-3.0-only */
#include "vin_command.h"

#include <stdio.h>
#include <string.h>
#include "ihds_can.h"
#include "usb_cdc.h"
#include "vin_read.h"

static bool terminal_current(uint32_t generation) {
    return usb_cdc_get_line_status(USB_CDC_INTERFACE_SHELL) &&
           usb_cdc_line_generation(USB_CDC_INTERFACE_SHELL) == generation;
}

static bool poll_terminal(void *ctx) {
    int ch = getchar();
    if (ch == EOF)
        clearerr(stdin);
    return ch == EOF || ch == '\r' || ch == '\n';
}

static void print_inventory(vin_status_t status,
                            const ihds_inventory_t *found) {
    if (status == VIN_ABSENT)
        puts("No i-HDS responders detected");
    else if (status == VIN_GATEWAY)
        puts("Gateway EF detected. No supported i-HDS VIN reader responded.");
    else if (status == VIN_UNRESOLVED)
        puts("No supported i-HDS VIN reader responded");
    else if (status == VIN_INVALID)
        puts("Invalid i-HDS TesterPresent reply");
    else if (status != VIN_OK)
        puts(vin_status_name(status));
    else {
        printf("i-HDS VIN candidates in priority order:");
        for (unsigned i = 0; i < found->count; ++i)
            printf(" %02X", (unsigned)found->readers[i]);
        puts(found->gateway ? " (gateway EF also present)" : "");
    }
}

void vin_command(int argc, char **argv) {
    bool show = argc == 2 && !strcmp(argv[1], "show");
    bool inventory = argc == 2 && !strcmp(argv[1], "inventory");
    /* Only the automatic read can fall through to K-Line. */
    bool read_vin = OPENDIAG_HAS_KLINE && (argc == 1 || show);
    if (!read_vin && !inventory) {
        puts("Usage: " VIN_COMMAND_USAGE);
        return;
    }
    vin_owner_t owner = {.generation =
                             usb_cdc_line_generation(USB_CDC_INTERFACE_SHELL),
                         .current = terminal_current,
                         .poll = poll_terminal};
    if (inventory) {
        ihds_inventory_t found;
        puts("Scanning i-HDS CAN. Press Ctrl+C to cancel.");
        fflush(stdout);
        vin_status_t status = ihds_can_inventory(&owner, &found);
        if (terminal_current(owner.generation))
            print_inventory(status, &found);
        return;
    }
    vin_result_t result;
    puts("Reading VIN. Press Ctrl+C to cancel.");
    fflush(stdout);
    vin_status_t status = vin_read(&owner, &result);
    if (!terminal_current(owner.generation))
        return;
    if (status != VIN_OK) {
        puts(vin_status_name(status));
        return;
    }
    if (show)
        printf("VIN %s\n", result.text);
    else
        printf("VIN read, code %.3s, year code %c\n", result.text + 3,
               result.text[9]);
}
