/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * dabase_v2: Synaptics-style "Edge Motion" for the TPS43 pad on a split
 * peripheral.
 *
 * The pad driver publishes its absolute position (INPUT_ABS_X/Y plus
 * INPUT_ABS_MT_TRACKING_ID for the contact edges) over the split link. ZMK's
 * input listener ignores ABS, so this processor consumes it for free: while
 * a finger sits in a border zone of the pad it keeps emitting relative
 * deltas towards that border, so the pointer keeps going after the finger
 * has run out of pad - the feature the Windows touchpad drivers call Edge
 * Motion.
 *
 * The deltas are ordinary finger deltas, not a mode of their own: on the
 * normal layers they move the cursor, and on the scroll layer the listener's
 * override maps them to wheel ticks. One implementation therefore serves
 * both, and nothing here touches the pad's own 1:1 deltas (they pass through
 * untouched and the border push is added on top).
 *
 * Runs on the split central (the dongle), which is where the keymap layers
 * and the pad listener live. It is in the listener's base chain, so the
 * volume layer - whose override stops the chain - never sees it.
 */

#define DT_DRV_COMPAT dabase_tp_edge_motion

#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <drivers/input_processor.h>

#include "tps43_abs.h"

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if IS_ENABLED(CONFIG_SHELL)
#include <zephyr/shell/shell.h>
#endif

/* Emit at roughly the pad's report rate, like the velocity processor did. */
#define EP_TICK_MS 10

/* No ABS frame for this long means the stream stalled (split reconnect, pad
 * power cut, lost release): stop pushing instead of coasting blind. */
#define EP_RESYNC_MS 200

/* Cap for one tick's delta so a stalled or resumed tick cannot fling the
 * pointer across the screen. */
#define EP_MAX_STEP 120

struct tp_edge_config {
    int32_t width_counts;
    int32_t height_counts;
    int32_t margin_counts;
    int32_t speed_min;
    int32_t speed_max;
    int32_t ramp_ms;
    bool invert_x;
    bool invert_y;
};

struct tp_edge_data {
    const struct tp_edge_config *config;

    bool touching;
    bool have_x;
    bool have_y;
    bool engaged;
    bool enabled;

    int32_t contact_id;
    int32_t abs_x;
    int32_t abs_y;

    int64_t engage_ms;
    int64_t last_abs_ms;
    int64_t last_tick_ms;

    float rem_x;
    float rem_y;

    const struct device *input_dev;
    struct k_work_delayable timer;

    /* live-tunable copies of the config */
    int32_t width_counts;
    int32_t height_counts;
    int32_t margin_counts;
    int32_t speed_min;
    int32_t speed_max;
    int32_t ramp_ms;
};

/* Which border zones the current position is in. -1 is the low-count edge,
 * +1 the high-count edge, 0 means "inside". A corner sets both, which is
 * how a corner produces diagonal movement. */
static bool ep_zone(const struct tp_edge_data *d, int8_t *sx, int8_t *sy) {
    int32_t margin = d->margin_counts;

    *sx = 0;
    *sy = 0;

    if (margin < 1) {
        margin = 1;
    }

    if (d->abs_x <= margin) {
        *sx = -1;
    } else if (d->abs_x >= d->width_counts - margin) {
        *sx = 1;
    }

    if (d->abs_y <= margin) {
        *sy = -1;
    } else if (d->abs_y >= d->height_counts - margin) {
        *sy = 1;
    }

    return *sx != 0 || *sy != 0;
}

static bool ep_in_zone(const struct tp_edge_data *d) {
    int8_t sx, sy;

    return ep_zone(d, &sx, &sy);
}

static void ep_report(struct tp_edge_data *d, int32_t x, int32_t y) {
    if (d->input_dev == NULL || !device_is_ready(d->input_dev)) {
        return;
    }

    if (x != 0 && y != 0) {
        input_report(d->input_dev, INPUT_EV_REL, INPUT_REL_X, x, false, K_NO_WAIT);
        input_report(d->input_dev, INPUT_EV_REL, INPUT_REL_Y, y, true, K_NO_WAIT);
    } else if (x != 0) {
        input_report(d->input_dev, INPUT_EV_REL, INPUT_REL_X, x, true, K_NO_WAIT);
    } else {
        input_report(d->input_dev, INPUT_EV_REL, INPUT_REL_Y, y, true, K_NO_WAIT);
    }
}

static void ep_timer_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct tp_edge_data *d = CONTAINER_OF(dwork, struct tp_edge_data, timer);
    int64_t now = k_uptime_get();
    int8_t sx, sy;

    if (!d->enabled || !d->touching || !d->have_x || !d->have_y ||
        (now - d->last_abs_ms) > EP_RESYNC_MS) {
        d->engaged = false;
        return;
    }

    if (!ep_zone(d, &sx, &sy)) {
        d->engaged = false;
        return;
    }

    if (!d->engaged) {
        d->engaged = true;
        d->engage_ms = now;
        d->last_tick_ms = now;
        d->rem_x = 0.0f;
        d->rem_y = 0.0f;
    }

    if (d->config->invert_x) {
        sx = -sx;
    }
    if (d->config->invert_y) {
        sy = -sy;
    }

    int64_t dt = now - d->last_tick_ms;
    if (dt < 1) {
        dt = 1;
    }
    if (dt > 30) {
        dt = 30;
    }
    d->last_tick_ms = now;

    /* Speed ramps from speed-min to speed-max while the finger stays in the
     * zone, so a short visit gives a nudge and holding against the border
     * gives a fast run. */
    float ramp = 1.0f;
    if (d->ramp_ms > 0) {
        ramp = (float)(now - d->engage_ms) / (float)d->ramp_ms;
        if (ramp < 0.0f) {
            ramp = 0.0f;
        } else if (ramp > 1.0f) {
            ramp = 1.0f;
        }
    }

    float speed = (float)d->speed_min + (float)(d->speed_max - d->speed_min) * ramp;
    float px = speed * ((float)dt / 1000.0f);
    if (px > EP_MAX_STEP) {
        px = EP_MAX_STEP;
    }

    /* Corners move diagonally at the same total speed, not sqrt(2) faster. */
    float mag = (sx != 0 && sy != 0) ? 1.41421356f : 1.0f;

    d->rem_x += ((float)sx / mag) * px;
    d->rem_y += ((float)sy / mag) * px;

    int32_t ox = (int32_t)d->rem_x;
    int32_t oy = (int32_t)d->rem_y;
    d->rem_x -= (float)ox;
    d->rem_y -= (float)oy;

    if (ox != 0 || oy != 0) {
        ep_report(d, ox, oy);
    }

    k_work_reschedule(&d->timer, K_MSEC(EP_TICK_MS));
}

static int ep_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                           uint32_t param2, struct zmk_input_processor_state *state) {
    struct tp_edge_data *d = dev->data;
    int64_t now = k_uptime_get();

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    /* Only the pad's absolute channel matters; its relative deltas are
     * somebody else's business and are left exactly as they are. */
    if (event->type != INPUT_EV_ABS) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    d->input_dev = event->dev;

    if ((now - d->last_abs_ms) > EP_RESYNC_MS) {
        d->engaged = false;
        d->rem_x = 0.0f;
        d->rem_y = 0.0f;
    }
    d->last_abs_ms = now;

    switch (event->code) {
    case INPUT_ABS_MT_TRACKING_ID:
        if (event->value < 0) {
            d->touching = false;
            d->engaged = false;
            d->have_x = false;
            d->have_y = false;
            d->rem_x = 0.0f;
            d->rem_y = 0.0f;
            k_work_cancel_delayable(&d->timer);
        } else {
            if (event->value != d->contact_id) {
                d->contact_id = event->value;
                d->engaged = false;
                d->rem_x = 0.0f;
                d->rem_y = 0.0f;
            }
            d->touching = true;
        }
        return ZMK_INPUT_PROC_CONTINUE;

    case INPUT_ABS_X:
        d->abs_x = event->value;
        d->have_x = true;
        d->touching = true;
        break;

    case INPUT_ABS_Y:
        d->abs_y = event->value;
        d->have_y = true;
        d->touching = true;
        break;

    default:
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (d->touching && d->have_x && d->have_y) {
        if (ep_in_zone(d)) {
            if (!d->engaged) {
                d->engaged = true;
                d->engage_ms = now;
                d->last_tick_ms = now;
                d->rem_x = 0.0f;
                d->rem_y = 0.0f;
            }
            if (!k_work_delayable_is_pending(&d->timer)) {
                k_work_reschedule(&d->timer, K_MSEC(EP_TICK_MS));
            }
        } else {
            d->engaged = false;
            k_work_cancel_delayable(&d->timer);
        }
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static int ep_init(const struct device *dev) {
    struct tp_edge_data *d = dev->data;

    d->width_counts = d->config->width_counts;
    d->height_counts = d->config->height_counts;
    d->margin_counts = d->config->margin_counts;
    d->speed_min = d->config->speed_min;
    d->speed_max = d->config->speed_max;
    d->ramp_ms = d->config->ramp_ms;

    d->enabled = true;
    d->contact_id = -1;

    k_work_init_delayable(&d->timer, ep_timer_handler);
    return 0;
}

static struct zmk_input_processor_driver_api ep_api = {
    .handle_event = ep_handle_event,
};

#if IS_ENABLED(CONFIG_SHELL)
static struct tp_edge_data *ep_shell_data(void) {
    const struct device *dev = DEVICE_DT_INST_GET(0);

    if (!device_is_ready(dev)) {
        return NULL;
    }
    return dev->data;
}

static int ep_shell_status(const struct shell *sh, size_t argc, char **argv) {
    struct tp_edge_data *d = ep_shell_data();
    int8_t sx, sy;

    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    if (d == NULL) {
        return -ENODEV;
    }

    ep_zone(d, &sx, &sy);

    shell_print(sh, "edge motion: %s  touching:%d engaged:%d", d->enabled ? "on" : "off",
                d->touching, d->engaged);
    shell_print(sh, "  abs:%d,%d zone:dx=%d dy=%d", (int)d->abs_x, (int)d->abs_y, sx, sy);
    shell_print(sh, "  pad:%dx%d counts  margin:%d counts", (int)d->width_counts,
                (int)d->height_counts, (int)d->margin_counts);
    shell_print(sh, "  speed:%d..%d px/s  ramp:%d ms", (int)d->speed_min, (int)d->speed_max,
                (int)d->ramp_ms);
    shell_print(sh, "  contact:%d  remainders:%d,%d", (int)d->contact_id, (int)d->rem_x,
                (int)d->rem_y);
    return 0;
}

static int ep_shell_onoff(const struct shell *sh, size_t argc, char **argv) {
    struct tp_edge_data *d = ep_shell_data();

    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    if (d == NULL) {
        return -ENODEV;
    }

    d->enabled = !d->enabled;
    if (!d->enabled) {
        d->engaged = false;
        k_work_cancel_delayable(&d->timer);
    }
    shell_print(sh, "edge motion: %s", d->enabled ? "on" : "off");
    return 0;
}

static int ep_shell_margin(const struct shell *sh, size_t argc, char **argv) {
    struct tp_edge_data *d = ep_shell_data();
    int32_t v = (int32_t)strtol(argv[1], NULL, 10);

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }
    if (v < 1 || v > 1000) {
        shell_error(sh, "margin must be 1..1000 counts");
        return -EINVAL;
    }

    d->margin_counts = v;
    shell_print(sh, "margin: %d counts", (int)d->margin_counts);
    return 0;
}

static int ep_shell_speed(const struct shell *sh, size_t argc, char **argv) {
    struct tp_edge_data *d = ep_shell_data();
    int32_t lo = (int32_t)strtol(argv[1], NULL, 10);
    int32_t hi = (int32_t)strtol(argv[2], NULL, 10);

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }
    if (lo < 10 || hi > 5000 || lo > hi) {
        shell_error(sh, "usage: dabase_edge speed <min 10..5000> <max min..5000>");
        return -EINVAL;
    }

    d->speed_min = lo;
    d->speed_max = hi;
    shell_print(sh, "speed: %d..%d px/s", (int)d->speed_min, (int)d->speed_max);
    return 0;
}

static int ep_shell_ramp(const struct shell *sh, size_t argc, char **argv) {
    struct tp_edge_data *d = ep_shell_data();
    int32_t v = (int32_t)strtol(argv[1], NULL, 10);

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }
    if (v < 0 || v > 5000) {
        shell_error(sh, "ramp must be 0..5000 ms");
        return -EINVAL;
    }

    d->ramp_ms = v;
    shell_print(sh, "ramp: %d ms", (int)d->ramp_ms);
    return 0;
}

static int ep_shell_bounds(const struct shell *sh, size_t argc, char **argv) {
    struct tp_edge_data *d = ep_shell_data();
    int32_t w = (int32_t)strtol(argv[1], NULL, 10);
    int32_t h = (int32_t)strtol(argv[2], NULL, 10);

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }
    if (w < 100 || w > 8192 || h < 100 || h > 8192) {
        shell_error(sh, "usage: dabase_edge bounds <xcounts> <ycounts>");
        return -EINVAL;
    }

    d->width_counts = w;
    d->height_counts = h;
    shell_print(sh, "bounds: %dx%d counts", (int)d->width_counts, (int)d->height_counts);
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
    ep_sub,
    SHELL_CMD(status, NULL, "Show edge-motion state", ep_shell_status),
    SHELL_CMD(toggle, NULL, "Enable/disable edge motion", ep_shell_onoff),
    SHELL_CMD_ARG(margin, NULL, "<counts> (1..1000)", ep_shell_margin, 2, 0),
    SHELL_CMD_ARG(speed, NULL, "<min> <max> px/s", ep_shell_speed, 3, 0),
    SHELL_CMD_ARG(ramp, NULL, "<ms> (0..5000)", ep_shell_ramp, 2, 0),
    SHELL_CMD_ARG(bounds, NULL, "<xcounts> <ycounts>", ep_shell_bounds, 3, 0),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(dabase_edge, &ep_sub, "TPS43 edge motion (keep moving at the pad border)", NULL);
#endif

#define EP_INST(n)                                                                                 \
    static const struct tp_edge_config ep_config_##n = {                                           \
        .width_counts = DT_INST_PROP(n, width_counts),                                             \
        .height_counts = DT_INST_PROP(n, height_counts),                                           \
        .margin_counts = DT_INST_PROP(n, edge_margin_counts),                                      \
        .speed_min = DT_INST_PROP(n, speed_min),                                                   \
        .speed_max = DT_INST_PROP(n, speed_max),                                                   \
        .ramp_ms = DT_INST_PROP(n, ramp_ms),                                                       \
        .invert_x = DT_INST_PROP(n, invert_x),                                                     \
        .invert_y = DT_INST_PROP(n, invert_y),                                                     \
    };                                                                                             \
    static struct tp_edge_data ep_data_##n = {.config = &ep_config_##n};                           \
    DEVICE_DT_INST_DEFINE(n, ep_init, NULL, &ep_data_##n, &ep_config_##n, POST_KERNEL,             \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ep_api);

DT_INST_FOREACH_STATUS_OKAY(EP_INST)
