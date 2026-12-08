/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * dabase_v2: the layer-6 scroll scale, live-tunable.
 *
 * This is zmk,input-processor-scaler with one difference: the divisor is a
 * devicetree property copied into driver data instead of an input-processor
 * cell, so `dabase_scroll` can move it from the console while the pad is in
 * use. Remainders are tracked per axis exactly like the stock scaler
 * (track-remainders), so a divisor of 16 still turns 16 counts into one wheel
 * unit - only the size of that unit is now a decision that does not need a
 * flash.
 *
 * Only REL_X/REL_Y pass through here: the wheel values the mapper makes
 * further down the chain are somebody else's business. The edge-motion push
 * enters the same chain, so it scrolls at whatever rate this node is set to.
 */

#define DT_DRV_COMPAT dabase_tp_scroll_scale

#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <drivers/input_processor.h>

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if IS_ENABLED(CONFIG_SHELL)
#include <zephyr/shell/shell.h>
#endif

/* Below 1 a count cannot be divided, above this the wheel would stand still
 * for many millimetres of finger travel. */
#define SS_MIN_DIV 1
#define SS_MAX_DIV 256

struct scroll_scale_config {
    int32_t div_x;
    int32_t div_y;
};

struct scroll_scale_data {
    int32_t div_x;
    int32_t div_y;
};

/* One axis, with the leftover carried in the listener's per-processor
 * remainder block. Keeping the leftover signed means leftward/upward movement
 * accumulates exactly like rightward movement. */
static int scale_axis(struct input_event *event, int32_t div,
                      struct zmk_input_processor_state *state) {
    int32_t total = event->value;

    if (div < SS_MIN_DIV) {
        div = SS_MIN_DIV;
    }

    if (state != NULL && state->remainder != NULL) {
        total += *state->remainder;
        event->value = total / div;
        *state->remainder = (int16_t)(total - event->value * div);
    } else {
        event->value = total / div;
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static int scale_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                              uint32_t param2, struct zmk_input_processor_state *state) {
    struct scroll_scale_data *d = dev->data;

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    switch (event->code) {
    case INPUT_REL_X:
        return scale_axis(event, d->div_x, state);
    case INPUT_REL_Y:
        return scale_axis(event, d->div_y, state);
    default:
        return ZMK_INPUT_PROC_CONTINUE;
    }
}

static int scale_init(const struct device *dev) {
    struct scroll_scale_data *d = dev->data;
    const struct scroll_scale_config *c = dev->config;

    d->div_x = CLAMP(c->div_x, SS_MIN_DIV, SS_MAX_DIV);
    d->div_y = CLAMP(c->div_y, SS_MIN_DIV, SS_MAX_DIV);
    return 0;
}

static struct zmk_input_processor_driver_api scale_api = {
    .handle_event = scale_handle_event,
};

#if IS_ENABLED(CONFIG_SHELL)
static struct scroll_scale_data *ss_shell_data(void) {
    const struct device *dev = DEVICE_DT_INST_GET(0);

    if (!device_is_ready(dev)) {
        return NULL;
    }
    return dev->data;
}

static int ss_shell_cmd(const struct shell *sh, size_t argc, char **argv) {
    struct scroll_scale_data *d = ss_shell_data();

    if (d == NULL) {
        return -ENODEV;
    }

    if (argc >= 2) {
        int32_t x = (int32_t)strtol(argv[1], NULL, 10);
        int32_t y = (argc >= 3) ? (int32_t)strtol(argv[2], NULL, 10) : x;

        if (x < SS_MIN_DIV || x > SS_MAX_DIV || y < SS_MIN_DIV || y > SS_MAX_DIV) {
            shell_error(sh, "each divisor must be %d..%d counts", SS_MIN_DIV, SS_MAX_DIV);
            return -EINVAL;
        }

        d->div_x = x;
        d->div_y = y;
    }

    shell_print(sh, "scroll: x:%d y:%d counts per wheel tick (smaller = faster)",
                (int)d->div_x, (int)d->div_y);
    return 0;
}

SHELL_CMD_ARG_REGISTER(dabase_scroll, NULL,
                       "[<counts per wheel tick> [y]]\n"
                       "  no argument: show the current scale\n"
                       "  one value: set both axes\n"
                       "  two values: x and y\n"
                       "  smaller = faster (16 = a screen per ~4 mm of finger)",
                       ss_shell_cmd, 1, 2);
#endif

#define SS_INST(n)                                                                                 \
    static const struct scroll_scale_config ss_config_##n = {                                      \
        .div_x = DT_INST_PROP_OR(n, divisor_x, 8),                                                 \
        .div_y = DT_INST_PROP_OR(n, divisor_y, 8),                                                 \
    };                                                                                             \
    static struct scroll_scale_data ss_data_##n = {                                                \
        .div_x = DT_INST_PROP_OR(n, divisor_x, 8),                                                 \
        .div_y = DT_INST_PROP_OR(n, divisor_y, 8),                                                 \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, scale_init, NULL, &ss_data_##n, &ss_config_##n, POST_KERNEL,           \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &scale_api);

DT_INST_FOREACH_STATUS_OKAY(SS_INST)
