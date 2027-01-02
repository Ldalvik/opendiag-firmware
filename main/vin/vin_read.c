/* SPDX-License-Identifier: GPL-3.0-only */
#include "vin_read.h"

#include <string.h>
#include "esp_timer.h"
#include "board_features.h"
#include "honda_can.h"
#include "honda_kline.h"
#include "obd_can.h"
#include "obd_j1850.h"
#include "obd_kline.h"
#include "vif.h"

typedef struct {
    const vin_owner_t *owner;
    int64_t deadline;
    bool cancelled, expired;
    bool contact_checked;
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

/* VEHICLE.APP 8A4C checks property 80 before the first engine search.
 * The direct provider requires READ_VBATT > 7450 mV. The standalone
 * command has no retry prompt, so a failed check ends this scan. */
static vin_status_t classic_contact(scan_t *scan) {
    if (!OPENDIAG_HAS_OBD_SENSE || scan->contact_checked)
        return VIN_OK;
    int32_t mv = vif_vbatt_mv();
    if (!poll(scan))
        return VIN_CANCELLED;
    if (mv <= 7450)
        return VIN_CONTACT;
    scan->contact_checked = true;
    return VIN_OK;
}

static vin_status_t read_can_or_j1850(const vin_owner_t *owner,
                                      vin_result_t *out) {
    vin_can_observation_t seen;
    vin_status_t status = vin_can_observe(owner, true, &seen);
#if OPENDIAG_HAS_J1850
    /* Only silence on both CAN rates permits a J1850 probe. A CAN ECU
     * that does not answer Mode 09 or F190 still establishes the bus. */
    if (status == VIN_ABSENT && owner->poll(owner->ctx))
        return obd_j1850_read(owner, out);
#endif
    if (status != VIN_OK)
        return status;
    if (seen.bitrate == 500000) {
        status = classic_contact(owner->ctx);
        if (status != VIN_OK)
            return status;
        status = honda_can_read_observed(&seen, out);
        /* HDS retains its complete engine selection and K-Line blockers.
         * Missing VIN, rejection, partial transfer and faults stop here. */
        if (status != VIN_NO_ENGINE)
            return status;
    }
    if (!owner->poll(owner->ctx))
        return VIN_CANCELLED;
    status = obd_can_read(&seen, out);
    if (status != VIN_ABSENT)
        return status;
    if (!owner->poll(owner->ctx))
        return VIN_CANCELLED;
    return uds_can_read(&seen, out);
}

vin_status_t vin_read(const vin_owner_t *owner, vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!owner || !owner->current || !owner->poll || !out)
        return VIN_INVALID;
    scan_t scan = {.owner = owner,
                   .deadline = esp_timer_get_time() + VIN_READ_TIMEOUT_US};
    if (!poll(&scan))
        return scan.expired ? VIN_TIMEOUT : VIN_CANCELLED;
    vin_owner_t request = *owner;
    request.poll = poll;
    request.ctx = &scan;
    vin_result_t candidate = {0};
    vin_status_t status = read_can_or_j1850(&request, &candidate);
    /* Generic absence and HDS engine absence remain different results. */
    if (status == VIN_ABSENT && poll(&scan)) {
        status = classic_contact(&scan);
        if (status == VIN_OK)
            status = honda_kline_read(&request, &candidate);
        if (status == VIN_NO_ENGINE && poll(&scan))
            status = obd_kline_read(&request, &candidate);
    }
    if (!poll(&scan))
        return scan.expired ? VIN_TIMEOUT : VIN_CANCELLED;
    if (status == VIN_OK)
        *out = candidate;
    return status;
}
