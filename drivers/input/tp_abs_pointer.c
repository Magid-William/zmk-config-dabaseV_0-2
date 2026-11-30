/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * dabase_v2: TrackPoint-style velocity from a pad that lives on a split
 * peripheral.
 *
 * The pad driver publishes its absolute coordinates over the split link as
 * INPUT_EV_ABS events (INPUT_ABS_X/Y, plus INPUT_ABS_MT_TRACKING_ID for the
 * contact edges). ZMK's input listener ignores ABS completely, so those
 * events have no HID side effect; they exist only for this processor, which
 * turns the offset from the landing point into a cursor velocity.
 *
 * This runs on the split central (the dongle), which is the only part that
 * knows the active keymap layer. The listener only routes it on the layers
 * listed in `velocity-layers`, i.e. the ones whose override maps the pointer
 * to scrolling or volume. Normal layers never reach it, so the pad stays a
 * normal 1:1 trackpad there.
 *
 * While velocity mode is active this owns the pointer stream: the pad's own
 * relative deltas are dropped and replaced by synthetic ones from the tick
 * timer, so scrolling keeps going while the finger is held still (exactly
 * what the driver's on-device velocity path did before the pad moved to a
 * peripheral).
 */

#define DT_DRV_COMPAT dabase_tp_abs_pointer

#include <math.h>
#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <drivers/input_processor.h>
#include <zmk/keymap.h>

#include "tps43_abs.h"

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if IS_ENABLED(CONFIG_SHELL)
#include <zephyr/shell/shell.h>
#endif

/* Same limits as the driver's own velocity path. */
#define TP_MAX_DT_MS 30
#define TP_MAX_PX_PER_REPORT 120

/* Emit at roughly the pad's report rate. */
#define TP_TICK_MS 10

/* No ABS frame for this long means the stream stalled (split reconnect, pad
 * power cut): re-anchor instead of emitting one huge catch-up jump. */
#define TP_RESYNC_MS 200

/* Marker for our own injected frames. INPUT_REL_DIAL is ignored by the HID
 * listener and by the scroll/transform processors, so it is invisible to
 * everything except this driver, which uses it to recognise the X/Y pair it
 * has just reported itself. */
#define TP_INJECT_MARKER INPUT_REL_DIAL

struct tp_abs_config {
    const int *layers;
    size_t layers_len;
    int32_t deadzone_counts;
    int32_t radius_counts;
    int32_t max_speed;
};

struct tp_abs_data {
    const struct tp_abs_config *config;

    bool touching;
    bool have_anchor;
    bool have_x;
    bool have_y;
    int32_t contact_id;

    int32_t abs_x;
    int32_t abs_y;
    int32_t anchor_x;
    int32_t anchor_y;

    int64_t last_calc_ms;
    int64_t last_abs_ms;

    float rem_x;
    float rem_y;

    uint8_t inject_skip;

    const struct device *input_dev;
    struct k_work_delayable timer;

    /* live-tunable copies of the config */
    int32_t deadzone_counts;
    int32_t radius_counts;
    int32_t max_speed;
};

/* Radial sensitivity curve, same breakpoints as the driver's on-device path.
 *
 * Breakpoints (radius %, speed %): 0/0, 10/3, 50/20, 80/80, 90/100, 100/300.
 * A monotone cubic Hermite through those points stays smooth and monotonic.
 * The first 90% of the circle is fine control reaching the nominal 1x speed,
 * then the last 10% ramps hard to 3x.
 */
#define TP_CURVE_POINTS 6

static float tp_curve(float x) {
    static const float px[TP_CURVE_POINTS] = {0.0f, 0.10f, 0.50f, 0.80f, 0.90f, 1.00f};
    static const float py[TP_CURVE_POINTS] = {0.0f, 0.03f, 0.20f, 0.80f, 1.00f, 3.00f};

    if (x <= px[0]) {
        return py[0];
    }
    if (x >= px[TP_CURVE_POINTS - 1]) {
        return py[TP_CURVE_POINTS - 1];
    }

    int i = 0;
    while (i < TP_CURVE_POINTS - 2 && x > px[i + 1]) {
        i++;
    }

    float h = px[i + 1] - px[i];
    float s = (x - px[i]) / h;
    float s2 = s * s;
    float s3 = s2 * s;

    float slope = (py[i + 1] - py[i]) / h;
    float slope_prev = i > 0 ? (py[i] - py[i - 1]) / (px[i] - px[i - 1]) : slope;
    float slope_next =
        i < TP_CURVE_POINTS - 2 ? (py[i + 2] - py[i + 1]) / (px[i + 2] - px[i + 1]) : slope;

    float tangent0 = i == 0 ? slope : 2.0f * slope_prev * slope / (slope_prev + slope);
    float tangent1 =
        i == TP_CURVE_POINTS - 2 ? slope : 2.0f * slope * slope_next / (slope + slope_next);

    float h00 = 2.0f * s3 - 3.0f * s2 + 1.0f;
    float h10 = s3 - 2.0f * s2 + s;
    float h01 = -2.0f * s3 + 3.0f * s2;
    float h11 = s3 - s2;

    return h00 * py[i] + h10 * h * tangent0 + h01 * py[i + 1] + h11 * h * tangent1;
}

static bool tp_velocity_layer_active(const struct tp_abs_data *d) {
    for (size_t i = 0; i < d->config->layers_len; i++) {
        if (zmk_keymap_layer_active((uint8_t)d->config->layers[i])) {
            return true;
        }
    }
    return false;
}

static void tp_anchor(struct tp_abs_data *d, int64_t now) {
    d->anchor_x = d->abs_x;
    d->anchor_y = d->abs_y;
    d->have_anchor = true;
    d->last_calc_ms = now;
    d->rem_x = 0.0f;
    d->rem_y = 0.0f;
}

/* Compute this tick's velocity deltas. Returns false when there is nothing to
 * emit (inside the deadzone, no anchor, or no fresh position). */
static bool tp_compute(struct tp_abs_data *d, int32_t *out_x, int32_t *out_y) {
    int64_t now = k_uptime_get();

    *out_x = 0;
    *out_y = 0;

    if (!d->touching || !d->have_x || !d->have_y) {
        return false;
    }

    if (!d->have_anchor || (now - d->last_abs_ms) > TP_RESYNC_MS) {
        tp_anchor(d, now);
        return false;
    }

    int64_t dt = now - d->last_calc_ms;
    if (dt < 1) {
        dt = 1;
    }
    if (dt > TP_MAX_DT_MS) {
        dt = TP_MAX_DT_MS;
    }
    d->last_calc_ms = now;

    int32_t deadzone = d->deadzone_counts;
    int32_t radius = d->radius_counts;
    if (deadzone < 0) {
        deadzone = 0;
    }
    if (radius <= deadzone) {
        radius = deadzone + 1;
    }

    int64_t dx = (int64_t)d->abs_x - d->anchor_x;
    int64_t dy = (int64_t)d->abs_y - d->anchor_y;
    int64_t dist2 = dx * dx + dy * dy;

    if (dist2 <= (int64_t)deadzone * deadzone) {
        d->rem_x = 0.0f;
        d->rem_y = 0.0f;
        return false;
    }

    float dist = sqrtf((float)dist2);
    float norm = (dist - (float)deadzone) / (float)(radius - deadzone);
    if (norm < 0.0f) {
        norm = 0.0f;
    } else if (norm > 1.0f) {
        norm = 1.0f;
    }

    float speed = (float)d->max_speed * tp_curve(norm);
    float px = speed * ((float)dt / 1000.0f);
    if (px > TP_MAX_PX_PER_REPORT) {
        px = TP_MAX_PX_PER_REPORT;
    }

    d->rem_x += (float)dx / dist * px;
    d->rem_y += (float)dy / dist * px;

    int32_t ox = (int32_t)d->rem_x;
    int32_t oy = (int32_t)d->rem_y;
    d->rem_x -= (float)ox;
    d->rem_y -= (float)oy;

    if (ox == 0 && oy == 0) {
        return false;
    }

    *out_x = ox;
    *out_y = oy;
    return true;
}

static void tp_report(struct tp_abs_data *d, int32_t x, int32_t y) {
    if (d->input_dev == NULL || !device_is_ready(d->input_dev)) {
        return;
    }

    /* Marker first: the listener re-raises these into this driver, and the
     * marker tells it that the X/Y pair belongs to us. */
    input_report(d->input_dev, INPUT_EV_REL, TP_INJECT_MARKER, 1, false, K_NO_WAIT);
    input_report(d->input_dev, INPUT_EV_REL, INPUT_REL_X, x, false, K_NO_WAIT);
    input_report(d->input_dev, INPUT_EV_REL, INPUT_REL_Y, y, true, K_NO_WAIT);
}

static void tp_timer_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct tp_abs_data *d = CONTAINER_OF(dwork, struct tp_abs_data, timer);

    if (!d->touching || !tp_velocity_layer_active(d) ||
        (k_uptime_get() - d->last_abs_ms) > TP_RESYNC_MS) {
        LOG_DBG("velocity tick stopped (touching %d)", d->touching);
        return;
    }

    int32_t x, y;
    if (tp_compute(d, &x, &y)) {
        tp_report(d, x, y);
    }

    k_work_reschedule(&d->timer, K_MSEC(TP_TICK_MS));
}

static int tp_abs_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                               uint32_t param2, struct zmk_input_processor_state *state) {
    struct tp_abs_data *d = dev->data;
    int64_t now = k_uptime_get();

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    switch (event->type) {
    case INPUT_EV_ABS: {
        /* A gap in the position stream means the finger left and the release
         * edge was lost (split notification dropped, pad power cycle). Start
         * the next contact from scratch instead of latching "touching"
         * forever: a latched contact makes layer 6 drop the pad's own deltas
         * while the tick timer is dead, which kills scrolling completely. */
        bool gap = (now - d->last_abs_ms) > TP_RESYNC_MS;

        d->input_dev = event->dev;
        d->last_abs_ms = now;

        switch (event->code) {
        case INPUT_ABS_MT_TRACKING_ID:
            /* Contact ids count up per touch and -1 means lifted. A repeated
             * id is the same contact, so a lost release edge just leaves
             * "touching" stale (harmless: no frames means no tick) while the
             * next contact still re-anchors, because its id differs. */
            if (event->value < 0) {
                d->touching = false;
                d->have_anchor = false;
                d->have_x = d->have_y = false;
                d->rem_x = d->rem_y = 0.0f;
                k_work_cancel_delayable(&d->timer);
            } else if (event->value != d->contact_id) {
                d->contact_id = event->value;
                d->touching = true;
                d->have_anchor = false;
                d->rem_x = d->rem_y = 0.0f;
                k_work_reschedule(&d->timer, K_MSEC(TP_TICK_MS));
            } else {
                d->touching = true;
                if (!k_work_delayable_is_pending(&d->timer)) {
                    k_work_reschedule(&d->timer, K_MSEC(TP_TICK_MS));
                }
            }
            break;
        case INPUT_ABS_X:
        case INPUT_ABS_Y:
            /* The pad only exports position while a finger is down, so a
             * position frame also means "touching". Needed when the finger
             * landed before the velocity layer was pressed (the tracking-id
             * edge happened on a layer where this processor is not in the
             * chain) and to recover from a lost release edge. */
            if (gap || !d->touching) {
                d->touching = true;
                d->have_anchor = false;
                d->rem_x = d->rem_y = 0.0f;
            }
            if (!k_work_delayable_is_pending(&d->timer)) {
                k_work_reschedule(&d->timer, K_MSEC(TP_TICK_MS));
            }
            if (event->code == INPUT_ABS_X) {
                d->abs_x = event->value;
                d->have_x = true;
            } else {
                d->abs_y = event->value;
                d->have_y = true;
            }
            break;
        default:
            break;
        }
        return ZMK_INPUT_PROC_CONTINUE;
    }

    case INPUT_EV_REL:
        if (event->code == TP_INJECT_MARKER) {
            /* Start of a frame we just reported ourselves. */
            d->inject_skip = 2;
            return ZMK_INPUT_PROC_CONTINUE;
        }

        if (event->code != INPUT_REL_X && event->code != INPUT_REL_Y) {
            return ZMK_INPUT_PROC_CONTINUE;
        }

        if (d->inject_skip > 0) {
            if (event->code == INPUT_REL_Y) {
                d->inject_skip = 0;
            } else {
                d->inject_skip--;
            }
            return ZMK_INPUT_PROC_CONTINUE;
        }

        if (!d->touching || !tp_velocity_layer_active(d) ||
            !k_work_delayable_is_pending(&d->timer)) {
            /* Not our frame, or the tick timer is not running: leave the
             * pad's own 1:1 delta in place. Dropping it while nothing
             * replaces it is what makes scrolling stop dead. */
            return ZMK_INPUT_PROC_CONTINUE;
        }

        /* Velocity mode owns the pointer: drop the pad's own delta so it does
         * not scroll twice, and let the tick timer do the moving. STOP also
         * keeps the report from being synced, so no empty HID report. */
        event->value = 0;
        return ZMK_INPUT_PROC_STOP;

    default:
        return ZMK_INPUT_PROC_CONTINUE;
    }
}

static int tp_abs_init(const struct device *dev) {
    struct tp_abs_data *d = dev->data;

    d->deadzone_counts = d->config->deadzone_counts;
    d->radius_counts = d->config->radius_counts;
    d->max_speed = d->config->max_speed;

    k_work_init_delayable(&d->timer, tp_timer_handler);
    return 0;
}

static struct zmk_input_processor_driver_api tp_abs_api = {
    .handle_event = tp_abs_handle_event,
};

#if IS_ENABLED(CONFIG_SHELL)
static int tp_shell_status(const struct shell *sh, size_t argc, char **argv) {
    struct tp_abs_data *d = DEVICE_DT_INST_GET(0)->data;

    shell_print(sh, "touch:%d id:%d anchor:%d pos:%d,%d anchor_at:%d,%d", d->touching,
                d->contact_id, d->have_anchor, d->abs_x, d->abs_y, d->anchor_x, d->anchor_y);
    shell_print(sh, "deadzone:%d counts  radius:%d counts  speed:%d px/s", d->deadzone_counts,
                d->radius_counts, d->max_speed);
    shell_print(sh, "velocity layers (%d):", (int)d->config->layers_len);
    for (size_t i = 0; i < d->config->layers_len; i++) {
        shell_print(sh, "  layer %d active:%d", d->config->layers[i],
                    zmk_keymap_layer_active((uint8_t)d->config->layers[i]));
    }
    shell_print(sh, "velocity layers active:%d  layer state:0x%08x", tp_velocity_layer_active(d),
                (unsigned int)zmk_keymap_layer_state());
    return 0;
}

static int tp_shell_deadzone(const struct shell *sh, size_t argc, char **argv) {
    struct tp_abs_data *d = DEVICE_DT_INST_GET(0)->data;
    int32_t v = (int32_t)strtol(argv[1], NULL, 10);

    if (v < 0 || v > 1000) {
        shell_error(sh, "deadzone must be 0..1000 counts");
        return -EINVAL;
    }
    d->deadzone_counts = v;
    d->have_anchor = false;
    shell_print(sh, "deadzone: %d counts", d->deadzone_counts);
    return 0;
}

static int tp_shell_radius(const struct shell *sh, size_t argc, char **argv) {
    struct tp_abs_data *d = DEVICE_DT_INST_GET(0)->data;
    int32_t v = (int32_t)strtol(argv[1], NULL, 10);

    if (v < 1 || v > 4096) {
        shell_error(sh, "radius must be 1..4096 counts");
        return -EINVAL;
    }
    d->radius_counts = v;
    d->have_anchor = false;
    shell_print(sh, "radius: %d counts", d->radius_counts);
    return 0;
}

static int tp_shell_speed(const struct shell *sh, size_t argc, char **argv) {
    struct tp_abs_data *d = DEVICE_DT_INST_GET(0)->data;
    int32_t v = (int32_t)strtol(argv[1], NULL, 10);

    if (v < 50 || v > 5000) {
        shell_error(sh, "speed must be 50..5000 px/s");
        return -EINVAL;
    }
    d->max_speed = v;
    shell_print(sh, "speed: %d px/s", d->max_speed);
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
    tp_sub,
    SHELL_CMD(status, NULL, "Show velocity state", tp_shell_status),
    SHELL_CMD_ARG(deadzone, NULL, "<counts> (0..1000)", tp_shell_deadzone, 2, 0),
    SHELL_CMD_ARG(radius, NULL, "<counts> (1..4096)", tp_shell_radius, 2, 0),
    SHELL_CMD_ARG(speed, NULL, "<px/s> (50..5000)", tp_shell_speed, 2, 0),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(dabase_tp, &tp_sub, "TPS43 absolute-position velocity tuning", NULL);
#endif

#define TP_LAYER_IDX(i, n) DT_INST_PROP_BY_IDX(n, velocity_layers, i)

#define TP_INST(n)                                                                                 \
    static const int tp_layers_##n[] = {                                                           \
        LISTIFY(DT_INST_PROP_LEN(n, velocity_layers), TP_LAYER_IDX, (, ), n)};                     \
    static const struct tp_abs_config tp_config_##n = {                                            \
        .layers = tp_layers_##n,                                                                   \
        .layers_len = DT_INST_PROP_LEN(n, velocity_layers),                                        \
        .deadzone_counts = DT_INST_PROP(n, deadzone_counts),                                       \
        .radius_counts = DT_INST_PROP(n, radius_counts),                                           \
        .max_speed = DT_INST_PROP(n, max_speed),                                                   \
    };                                                                                             \
    static struct tp_abs_data tp_data_##n = {.config = &tp_config_##n};                            \
    DEVICE_DT_INST_DEFINE(n, tp_abs_init, NULL, &tp_data_##n, &tp_config_##n, POST_KERNEL,         \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &tp_abs_api);

DT_INST_FOREACH_STATUS_OKAY(TP_INST)
