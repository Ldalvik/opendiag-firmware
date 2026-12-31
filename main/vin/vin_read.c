/* SPDX-License-Identifier: GPL-3.0-only */
#include "vin_read.h"

#include <string.h>
#include "esp_timer.h"
#include "honda_can.h"
#include "honda_kline.h"
#include "vif.h"

typedef struct {
    const vin_owner_t *owner;
    int64_t deadline;
    bool cancelled, expired;
} scan_t;

static bool poll(void *ctx) {
    scan_t *scan = ctx;
    if (!scan->cancelled) {
        scan->expired = esp_timer_get_time() >= scan->deadline;
        scan->cancelled = scan->expired || vif_shell_abort_pending() ||
                          !scan->owner->current(scan->owner->generation) ||
                          !scan->owner->poll(scan->owner->ctx);
    }
    return !scan->cancelled;
}

vin_status_t vin_read(const vin_owner_t *owner, vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!owner || !owner->current || !owner->poll || !out)
        return VIN_INVALID;
    scan_t scan = {.owner = owner, .deadline = esp_timer_get_time() + 60000000};
    if (!poll(&scan))
        return scan.expired ? VIN_TIMEOUT : VIN_CANCELLED;
    vin_owner_t request = *owner;
    request.poll = poll;
    request.ctx = &scan;
    vin_result_t candidate = {0};
    vin_status_t status = honda_can_read(&request, &candidate);
    /* Only a completed clean search with no K-Line blocker may broaden.
     * A known engine with no VIN, partial reply or failed close ends here. */
    if (status == VIN_NO_ENGINE && poll(&scan))
        status = honda_kline_read(&request, &candidate);
    if (!poll(&scan))
        return scan.expired ? VIN_TIMEOUT : VIN_CANCELLED;
    if (status == VIN_OK)
        *out = candidate;
    return status;
}
