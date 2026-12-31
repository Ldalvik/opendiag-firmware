/* SPDX-License-Identifier: GPL-3.0-only */
#include "honda_kline.h"

#include <string.h>
#include "kline_honda.h"
#include "vif.h"

#define OWNER VIF_OWNER_SHELL
#define BUS VIF_BUS_KLINE

typedef struct {
    vin_owner_t owner;
    bool claimed, cancelled;
    bool selected;
    honda_profile_t profile;
    esp_err_t open_error;
} session_t;

static bool current(void *ctx) {
    session_t *s = ctx;
    if (!s->cancelled)
        s->cancelled = vif_shell_abort_pending() ||
                       !s->owner.current(s->owner.generation) ||
                       !s->owner.poll(s->owner.ctx);
    return !s->cancelled;
}

static honda_transfer_t call_worker(session_t *s, kline_honda_call_t *call) {
    if (!s->claimed || !current(s))
        return HONDA_ERROR;
    call->generation = s->owner.generation;
    call->current = s->owner.current;
    call->poll = current;
    call->ctx = s;
    return vif_bus_ioctl(OWNER, BUS, BUS_IOCTL_KLINE_HONDA, call, call)
               ? HONDA_ERROR
               : call->result;
}

static bool configure(bus_param_t parameter, uint32_t value) {
    return vif_bus_param_set(OWNER, BUS, parameter, value) == 0;
}

static bool open_session(session_t *s) {
    if (!current(s) || vif_bus_current(OWNER, BUS) != VIF_BUS_NONE)
        return false;
    s->open_error = vif_bus_open(OWNER, BUS, NULL);
    if (s->open_error != ESP_OK) {
        /* A failed open can retain its own unfinished cleanup claim. */
        s->claimed = vif_bus_current(OWNER, BUS) == BUS;
        return false;
    }
    s->claimed = true;
    return configure(BUS_P_K_LINE_ONLY, 0) &&
           configure(BUS_P_KLINE_FRAME_MODE, BUS_KLINE_FRAME_ISO9141) &&
           configure(BUS_P_CHECKSUM_RX, 0) && configure(BUS_P_CHECKSUM_TX, 0);
}

static honda_transfer_t start(void *ctx, unsigned slot) {
    session_t *s = ctx;
    kline_honda_call_t call = {.operation = KLINE_HONDA_START,
                               .slot = slot,
                               .profile = s->selected ? s->profile
                                          : slot == 0 ? HONDA_FI
                                          : slot == 1 ? HONDA_PDI
                                                      : HONDA_PFI};
    return call_worker(s, &call);
}

static honda_transfer_t read_packet(void *ctx, const uint8_t *request,
                                    size_t length, uint8_t *reply,
                                    size_t capacity, size_t *received,
                                    unsigned sends) {
    kline_honda_call_t call = {.operation = KLINE_HONDA_READ, .sends = sends};
    *received = 0;
    if (!request || length > sizeof(call.request))
        return HONDA_ERROR;
    memcpy(call.request, request, length);
    call.length = length;
    honda_transfer_t status = call_worker(ctx, &call);
    if (status == HONDA_REPLY) {
        if (call.received > capacity)
            return HONDA_ERROR;
        memcpy(reply, call.reply, call.received);
        *received = call.received;
    }
    return status;
}

static bool close_session(session_t *s) {
    if (!s->claimed)
        return true;
    esp_err_t status = vif_bus_close(OWNER, BUS);
    if (status == ESP_OK)
        s->claimed = false;
    return status == ESP_OK;
}

static bool finish(void *ctx) {
    session_t *s = ctx;
    kline_honda_call_t call = {.operation = KLINE_HONDA_STOP,
                               .stop = HONDA_STOP_COMMS};
    bool clean = call_worker(s, &call) == HONDA_REPLY;
    return close_session(s) && clean;
}

static bool select_engine(void *ctx, honda_profile_t profile, unsigned slot) {
    session_t *s = ctx;
    s->selected = true;
    s->profile = profile;
    if (profile == HONDA_DIE || profile == HONDA_PDI) {
        /* HDS releases the discriminator channel before opening the diesel. */
        if (!finish(s) || !open_session(s))
            return false;
        kline_honda_call_t call = {
            .operation = KLINE_HONDA_START, .profile = profile, .slot = slot};
        return call_worker(s, &call) == HONDA_REPLY;
    }
    kline_honda_call_t call = {.operation = KLINE_HONDA_SELECT,
                               .profile = profile};
    return call_worker(s, &call) != HONDA_ERROR;
}

static bool stop(void *ctx, honda_stop_t stop) {
    kline_honda_call_t call = {.operation = KLINE_HONDA_STOP, .stop = stop};
    return call_worker(ctx, &call) == HONDA_REPLY;
}

static bool delay(void *ctx, unsigned ms) {
    kline_honda_call_t call = {.operation = KLINE_HONDA_DELAY, .delay_ms = ms};
    return call_worker(ctx, &call) == HONDA_REPLY;
}

vin_status_t honda_kline_read(const vin_owner_t *owner, vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!owner || !owner->current || !owner->poll || !out)
        return VIN_INVALID;
    session_t session = {.owner = *owner};
    if (!current(&session))
        return VIN_CANCELLED;
    if (vif_bus_current(OWNER, BUS) != VIF_BUS_NONE)
        return VIN_BUSY;
    if (!open_session(&session)) {
        bool busy =
            session.open_error == ESP_ERR_INVALID_STATE && !session.claimed;
        close_session(&session);
        return session.cancelled ? VIN_CANCELLED
               : busy            ? VIN_BUSY
                                 : VIN_IO_ERROR;
    }
    const honda_vin_io_t io = {.ctx = &session,
                               .current = current,
                               .start = start,
                               .read = read_packet,
                               .select = select_engine,
                               .stop = stop,
                               .delay = delay,
                               .finish = finish};
    return honda_vin_read(&io, out);
}
