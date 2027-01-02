/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_vif.h"
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "kline_codec.h"
#include "micu_internal.h"
#include "usb_cdc.h"
#include "vif.h"

#define OWNER VIF_OWNER_SHELL
#define BUS VIF_BUS_KLINE

typedef struct {
    bool claimed, counted, cancelled, testing, interrupted, keepalive_failed;
    uint32_t sequence, tx_end_us, last_poll_us, rx_us;
    uint32_t console;
    bus_stats_t baseline;
} channel_t;

/* Also called by the UART worker. Only read nonblocking guard state here. */
static bool console_current(uint32_t generation) {
    return !vif_shell_abort_pending() &&
           usb_cdc_get_line_status(USB_CDC_INTERFACE_SHELL) &&
           generation == usb_cdc_line_generation(USB_CDC_INTERFACE_SHELL);
}

static bool active(channel_t *c) {
    if (c->cancelled)
        return false;
    if (c->testing)
        return console_current(c->console);
    /* The nonblocking console latches EOF on an idle read. */
    int ch = getchar();
    if (ch == EOF)
        clearerr(stdin);
    c->cancelled = ch == 3 || !console_current(c->console);
    return !c->cancelled;
}

static bool healthy(channel_t *c, bus_stats_t *now) {
    const bus_stats_t *b = &c->baseline;
    return c->claimed && active(c) && vif_bus_is_open(OWNER, BUS) &&
           !vif_bus_stats(BUS, now) && now->rx_io_errors == b->rx_io_errors &&
           now->rx_bad_checksum == b->rx_bad_checksum &&
           now->rx_short == b->rx_short && now->rx_too_long == b->rx_too_long &&
           now->rx_dropped == b->rx_dropped &&
           now->rx_overrun == b->rx_overrun && now->rx_break == b->rx_break &&
           now->rx_frame_err == b->rx_frame_err &&
           now->tx_echo_bad == b->tx_echo_bad &&
           now->tx_echo_missing == b->tx_echo_missing;
}

/* Account for every received byte between writes, including fragments
 * that have not formed a queue entry yet. */
static bool idle(channel_t *c) {
    bus_stats_t now;
    bus_msg_t msg;
    uint8_t byte;
    bus_msg_init(&msg, &byte, 1);
    return healthy(c, &now) && now.rx_bytes == c->baseline.rx_bytes &&
           vif_bus_recv(OWNER, BUS, &msg, 0) == BUS_ERR_TIMEOUT;
}

static bool release(channel_t *c) {
    if (c->claimed && vif_bus_close(OWNER, BUS) != ESP_OK)
        return false;
    c->claimed = false;
    return true;
}

/* A quiet shell queue can still hide a partial message on the worker. */
static bool settled(channel_t *c) {
    return idle(c) &&
           !vif_bus_ioctl(OWNER, BUS, BUS_IOCTL_KLINE_SETTLE, &c->sequence,
                          NULL) &&
           idle(c);
}

static micu_status_t close_channel(void *ctx) {
    channel_t *c = ctx;
    bool clean = settled(c);
    if (!release(c))
        return MICU_CLOSE_FAILED;
    if (!active(c))
        return MICU_CANCELLED;
    return clean ? MICU_OK : MICU_IO_ERROR;
}

static bool configure(bus_param_t key, uint32_t value) {
    uint32_t actual;
    return !vif_bus_param_set(OWNER, BUS, key, value) &&
           !vif_bus_param_get(OWNER, BUS, key, &actual) && value == actual;
}

/* W and wake-pulse parameters are milliseconds. P3/P4 are half-ms ticks.
 * Read back the requested values before allowing the first pulse. */
static bool configure_wake(void) {
    static const struct {
        bus_param_t key;
        uint16_t ms;
    } timing[] = {
        {BUS_P_TIDLE, 300},  {BUS_P_TINIL, 25},   {BUS_P_TWUP, 50},
        {BUS_P_W0_MIN, 300}, {BUS_P_W1_MAX, 300}, {BUS_P_W2_MAX, 20},
        {BUS_P_W3_MAX, 20},  {BUS_P_W4_MAX, 50},  {BUS_P_W5_MIN, 300},
    };
    for (size_t i = 0; i < sizeof timing / sizeof timing[0]; ++i)
        if (!configure(timing[i].key, timing[i].ms))
            return false;
    return true;
}

static micu_open_t open_channel(void *ctx, micu_family_t family) {
    channel_t *c = ctx;
    if (c->claimed || !active(c) || vif_bus_current(OWNER, BUS) != VIF_BUS_NONE)
        return MICU_OPEN_ERROR;
    *c = (channel_t){.counted = family == MICU_COUNTED, .console = c->console};
    esp_err_t rc = vif_bus_open(OWNER, BUS, NULL);
    c->claimed = vif_bus_current(OWNER, BUS) == BUS;
    /* Pin 15 must be available for the mirrored K+L wake. Keep the
     * driver's fresh 8N1, checksum and zero retransmission defaults. */
    if (rc != ESP_OK || !c->claimed || vif_bus_stats(BUS, &c->baseline) ||
        !configure(BUS_P_K_LINE_ONLY, 0) ||
        !configure(BUS_P_DATA_RATE, 10400) ||
        !configure(BUS_P_KLINE_FRAME_MODE, BUS_KLINE_FRAME_ISO14230) ||
        !configure(BUS_P_P3_MIN, c->counted ? 0 : 110) ||
        !configure(BUS_P_P4_MIN, c->counted ? 0 : 10) || !configure_wake() ||
        !idle(c)) {
        release(c);
        return MICU_OPEN_ERROR;
    }
    return MICU_OPENED;
}

static bool initialize(channel_t *c, bus_ioctl_t op, bus_init_t *init) {
    /* A KWP key pair on a five-baud wake must not add a generic F1
     * StopCommunication to a body session that uses tester F0. */
    init->micu_wake = true;
    init->micu_current = console_current;
    init->micu_generation = c->console;
    init->micu_sequence = c->sequence;
    if (!idle(c) || vif_bus_ioctl(OWNER, BUS, op, init, init))
        return false;
    /* The wake waveform itself can be seen by the UART as a break or
     * framing error. Carry all other counters across the ioctl. */
    bus_stats_t now;
    if (vif_bus_stats(BUS, &now))
        return false;
    c->baseline.rx_break = now.rx_break;
    c->baseline.rx_frame_err = now.rx_frame_err;
    return healthy(c, &now);
}

static micu_tx_t five_baud(void *ctx, uint8_t address, uint8_t keys[2]) {
    channel_t *c = ctx;
    bus_link_t link;
    bus_stats_t now;
    bus_init_t init = {.address = address};
    /* Check the current handshake even if an earlier session recorded a
     * missing inverse address in the cumulative driver statistics. */
    if (address != 0x46 || !idle(c) ||
        !configure(BUS_P_FIVE_BAUD_MOD, BUS_FIVE_BAUD_STD_INIT) ||
        !configure(BUS_P_W5_MIN, c->counted ? 300 : 700) ||
        !configure(BUS_P_W4_MIN, c->counted ? 50 : 25) ||
        !initialize(c, BUS_IOCTL_FIVE_BAUD_INIT, &init) ||
        vif_bus_ioctl(OWNER, BUS, BUS_IOCTL_GET_LINK, NULL, &link) ||
        !healthy(c, &now) || now.init_no_addr != c->baseline.init_no_addr ||
        !link.connected || link.address != address || link.baud < 10192 ||
        link.baud > 10608 || link.w1_us > 300000 || link.w2_us > 20000 ||
        link.w3_us > 20000 || link.w4_us > 50000 ||
        (init.key[0] != 0x8f && init.key[1] != 0x8f) ||
        memcmp(link.key, init.key, 2) || !idle(c))
        return MICU_TX_ERROR;
    memcpy(keys, init.key, 2);
    return MICU_SENT;
}

static micu_tx_t fast_wake(channel_t *c, const uint8_t *bytes, size_t len) {
    bus_init_t init = {.address = 0x46,
                       .msg_len = len,
                       .raw_response = true,
                       .no_response = true,
                       .tx_flags = BUS_TX_NO_CHECKSUM};
    if (len > sizeof init.msg)
        return MICU_TX_ERROR;
    memcpy(init.msg, bytes, len);
    if (!initialize(c, BUS_IOCTL_FAST_INIT, &init))
        return MICU_TX_ERROR;
    c->tx_end_us = init.tx_end_us;
    return MICU_SENT;
}

static micu_tx_t transmit(channel_t *c, const uint8_t *bytes, size_t len,
                          uint32_t *end) {
    bus_msg_t msg;
    bus_msg_tx(&msg, bytes, len, 0);
    uint32_t flags = BUS_TX_CHECK_RX | BUS_TX_NO_CHECKSUM;
    if (!idle(c) || vif_bus_submit(OWNER, BUS, &msg, flags, c->sequence))
        return MICU_NOT_SENT;
    bus_tx_result_t tx;
    if (vif_bus_tx_wait(OWNER, BUS) || !vif_bus_tx_poll(OWNER, BUS, &tx) ||
        !tx.complete)
        return MICU_TX_ERROR;
    if (!tx.started)
        return MICU_NOT_SENT;
    if (!tx.ended || tx.status)
        return MICU_TX_ERROR;
    *end = tx.ended_us;
    return MICU_SENT;
}

static micu_tx_t send_frame(void *ctx, bool fast, const uint8_t *bytes,
                            size_t len) {
    channel_t *c = ctx;
    c->last_poll_us = 0;
    if (fast)
        return fast_wake(c, bytes, len);
    return transmit(c, bytes, len, &c->tx_end_us);
}

/* One checked dequeue for discovery, lighting and post-reply observation.
 * A queue timeout is only an empty poll. It cannot settle a transaction. */
static int poll_frame(channel_t *c, micu_frame_t *frame, TickType_t ticks) {
    bus_msg_t msg;
    bus_msg_init(&msg, frame->bytes, sizeof frame->bytes);
    int n = vif_bus_recv(OWNER, BUS, &msg, ticks);
    frame->previous_poll_us = c->last_poll_us;
    c->last_poll_us = (uint32_t)esp_timer_get_time() - c->tx_end_us;
    if (n == BUS_ERR_TIMEOUT)
        return 0;
    bus_stats_t now;
    uint32_t age = msg.timestamp_us - c->tx_end_us;
    if (n <= 0 || n != msg.len || msg.status ||
        msg.sequence != c->sequence + 1 || !healthy(c, &now) ||
        age > c->last_poll_us)
        return -1;
    c->baseline.rx_bytes += msg.len;
    c->sequence = msg.sequence;
    c->rx_us = msg.timestamp_us;
    frame->len = msg.len;
    frame->elapsed_us = age;
    return 1;
}

static micu_rx_t receive_frame(void *ctx, micu_window_t window,
                               uint32_t deadline_us, micu_frame_t *frame) {
    channel_t *c = ctx;
    bool counted_read = c->counted && window == MICU_WINDOW_DISCOVERY;
    while (active(c) && vif_bus_is_open(OWNER, BUS)) {
        uint32_t elapsed = (uint32_t)esp_timer_get_time() - c->tx_end_us;
        if (counted_read && c->last_poll_us >= deadline_us)
            return MICU_RX_ERROR;
        /* Poll before expiry. A timely final may already be queued. */
        bool expired = elapsed >= deadline_us;
        int n = poll_frame(c, frame, expired ? 0 : 1);
        if (n < 0 || (n && !counted_read && frame->elapsed_us >= deadline_us))
            return MICU_RX_ERROR;
        if (n)
            return MICU_RX_FRAME;
        if (!expired)
            continue;
        frame->elapsed_us = elapsed;
        if (window == MICU_WINDOW_ACTIVATION && settled(c))
            return MICU_RX_WINDOW_END;
        if (window == MICU_WINDOW_DISCOVERY && !c->counted &&
            deadline_us == MICU_CLASSIC_READ_MS * 1000u && settled(c))
            return MICU_RX_SETTLED_EMPTY;
        return MICU_RX_ERROR;
    }
    return MICU_RX_ERROR;
}

static micu_io_t operations(channel_t *channel) {
    channel->console = usb_cdc_line_generation(USB_CDC_INTERFACE_SHELL);
    return (micu_io_t){.ctx = channel,
                       .open = open_channel,
                       .close = close_channel,
                       .send = send_frame,
                       .receive = receive_frame,
                       .five_baud = five_baud};
}

static micu_status_t finish(channel_t *channel, micu_status_t result) {
    /* Even a failed open or close can leave a retained VIF claim. */
    if (!release(channel) || result == MICU_CLOSE_FAILED)
        return MICU_CLOSE_FAILED;
    return channel->cancelled || channel->interrupted ? MICU_CANCELLED : result;
}

static micu_status_t scan(micu_family_t family, uint8_t link_count,
                          const micu_classic_profile_t *profile,
                          micu_result_t *out) {
    channel_t channel = {0};
    const micu_io_t io = operations(&channel);
    micu_status_t result = profile
                               ? micu_discover_classic(profile, &io, out)
                               : micu_discover(family, link_count, &io, out);
    return finish(&channel, result);
}

micu_status_t micu_vif_discover(micu_family_t family, uint8_t link_count,
                                micu_result_t *out) {
    return scan(family, link_count, NULL, out);
}

micu_status_t micu_vif_discover_classic(const micu_classic_profile_t *profile,
                                        micu_result_t *out) {
    return scan(MICU_CLASSIC, 0, profile, out);
}

typedef struct {
    char bytes[4];
    size_t used;
} stop_line_t;

/* Bound each pass so that a continuous stream of console input cannot
 * starve reception. A queued stop takes precedence over maintenance. */
static bool stop_requested(channel_t *c, stop_line_t *line) {
    for (unsigned i = 0; i < 32; ++i) {
        int ch = getchar();
        if (ch == EOF) {
            clearerr(stdin);
            break;
        }
        if (ch == 3) {
            /* Retain cancellation for the report without suppressing the
             * single release on a still-owned channel. */
            c->interrupted = true;
            return true;
        }
        if (ch == '\r' || ch == '\n') {
            if (!line->used ||
                (line->used == 3 && (!memcmp(line->bytes, "off", 3) ||
                                     !memcmp(line->bytes, "OFF", 3))))
                return true;
            line->used = 0;
        } else if (ch == '\b' || ch == 127) {
            if (line->used && line->used < sizeof line->bytes)
                --line->used;
        } else if (line->used < sizeof line->bytes) {
            line->bytes[line->used++] = ch;
        }
    }
    return false;
}

static micu_rx_t observe(void *ctx, const micu_lighting_route_t *route,
                         uint32_t until_us, uint32_t idle_ms,
                         micu_frame_t *frame) {
    channel_t *c = ctx;
    stop_line_t input = {0};
    uint32_t last = c->counted ? c->rx_us : c->tx_end_us;
    bool holding = !until_us;
    c->testing = true;
    if (holding) {
        printf("micu %s waiting for off. Press Enter or type off and press "
               "Enter.\n",
               route->name);
        fflush(stdout);
    }
    micu_rx_t rx = MICU_RX_CANCELLED;
    while (console_current(c->console) && vif_bus_is_open(OWNER, BUS)) {
        uint32_t now = (uint32_t)esp_timer_get_time();
        bool end = holding ? stop_requested(c, &input)
                           : now - c->tx_end_us >= until_us;
        bool due = !end && idle_ms && now - last >= idle_ms * 1000u;
        int n = poll_frame(c, frame, end || due ? 0 : 1);
        if (n) {
            c->keepalive_failed |= due && n < 0;
            rx = n > 0 ? MICU_RX_FRAME : MICU_RX_ERROR;
            break;
        }
        if (!end && !due) {
            bus_stats_t now_stats;
            if (!healthy(c, &now_stats)) {
                rx = MICU_RX_ERROR;
                break;
            }
            continue;
        }
        if (!settled(c)) {
            c->keepalive_failed |= due;
            rx = MICU_RX_ERROR;
            break;
        }
        if (end || stop_requested(c, &input)) {
            frame->elapsed_us = now - c->tx_end_us;
            rx = MICU_RX_WINDOW_END;
            break;
        }
        /* TesterPresent reloads only the maintenance interval. RX remains
         * relative to the original lamp request, including delayed finals. */
        uint8_t keep[] = {0x80, route->target, 0xf0, 2, 0x3e, 2, 0};
        keep[6] = kline_checksum(keep, 6);
        micu_tx_t tx = transmit(c, keep, sizeof keep, &last);
        if (tx != MICU_SENT) {
            /* A complete RX may win admission. Inspect it once, without
             * repeating maintenance or acting on an uncertain write. */
            c->keepalive_failed = true;
            rx = tx == MICU_NOT_SENT && poll_frame(c, frame, 0) > 0
                     ? MICU_RX_FRAME
                     : MICU_RX_ERROR;
            break;
        }
    }
    c->testing = false;
    return rx;
}

/* The token correlates a trusted operator's response with this invocation.
 * It is not a credential. Do not echo or persist the access line. */
static bool confirm(channel_t *c, micu_lighting_request_t *q) {
    char token[9], line[12];
    size_t used = 0;
    snprintf(token, sizeof token, "%08lx",
             (unsigned long)(uint32_t)esp_timer_get_time());
    printf("Confirm USA body KWP access (hidden): %s LEVEL VALIDATED\n", token);
    fflush(stdout);
    int64_t end = esp_timer_get_time() + 30000000;
    while (console_current(c->console) && esp_timer_get_time() < end) {
        int ch = getchar();
        if (ch == EOF) {
            clearerr(stdin);
            vTaskDelay(1);
        } else if (ch == '\r' || ch == '\n') {
            if (!used)
                continue;
            if (used != sizeof line || memcmp(line, token, 8) ||
                line[8] != ' ' || line[9] < '0' || line[9] > '9' ||
                line[10] != ' ' || (line[11] != '0' && line[11] != '1'))
                return false;
            q->level = line[9] - '0';
            q->validated = line[11] == '1';
            return true;
        } else if (ch == 3) {
            return false;
        } else if (used >= sizeof line || ch < 32 || ch > 126) {
            /* Discard the entire invalid line. A suffix is never a new
             * shell command. */
            used = sizeof line + 1;
        } else {
            line[used++] = ch;
        }
    }
    return false;
}

micu_status_t micu_vif_lighting(micu_lighting_request_t request,
                                micu_lighting_result_t *out) {
    if (!out)
        return MICU_INVALID;
    channel_t channel = {0};
    const micu_io_t io = operations(&channel);
    if (!confirm(&channel, &request)) {
        *out = (micu_lighting_result_t){.outcome = "access_unconfirmed",
                                        .release = "not_reached",
                                        .release_tx = MICU_NOT_SENT};
        return MICU_CANCELLED;
    }
    micu_status_t status = micu_lighting_run(&request, &io, observe, out);
    out->lost = !console_current(channel.console);
    if (out->lost && out->release_tx == MICU_NOT_SENT)
        out->release_state = MICU_LIGHT_SKIPPED;
    out->keepalive_failed = channel.keepalive_failed;
    return finish(&channel, status);
}
