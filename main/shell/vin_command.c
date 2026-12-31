/* SPDX-License-Identifier: GPL-3.0-only */
#include "vin_command.h"

#include <stdio.h>
#include <string.h>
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

void vin_command(int argc, char **argv) {
    bool show = argc == 2 && !strcmp(argv[1], "show");
    if (argc < 1 || argc > 2 || (argc == 2 && !show)) {
        puts("Usage: vin [show]");
        return;
    }
    vin_owner_t owner = {.generation =
                             usb_cdc_line_generation(USB_CDC_INTERFACE_SHELL),
                         .current = terminal_current,
                         .poll = poll_terminal};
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
