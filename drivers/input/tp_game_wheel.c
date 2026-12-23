/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * dabase_v2: game-compatible wheel notches while the gaming layer is active.
 *
 * The scroll layer keeps ZMK's smooth-scrolling descriptor, so each HID wheel
 * unit is only 1/16 of a normal wheel notch on the host. Desktop apps accept
 * those fractional deltas (Windows reports them as small WHEEL events), but
 * games that expect a standard mouse wheel notch - a 120-unit delta in Raw
 * Input/DirectInput - never see one. GTA V is the reference failure: the
 * laptop precision touchpad can produce full-size notches, the pad's smooth
 * stream cannot.
 *
 * This processor sits at the end of the listener's base chain, after the
 * scroll override has produced wheel events. On every non-gaming layer it
 * lets the normal smooth path through unchanged. While layer 4 (gaming) is
 * active it instead accumulates the incoming wheel units and emits only
 * complete notches (units-per-notch * 16, which the host turns into 120-unit
 * wheel events). The sub-notch remainder rides in the input listener's
 * remainder slot, partial events return STOP so no empty report is sent, and
 * horizontal wheel drift is dropped so games only receive deliberate vertical
 * clicks. Layer 6 desktop scrolling is completely untouched.
 */

#define DT_DRV_COMPAT dabase_tp_game_wheel

#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <drivers/input_processor.h>

#include <zmk/keymap.h>

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if IS_ENABLED(CONFIG_SHELL)
#include <zephyr/shell/shell.h>
#endif

#define GW_MIN_UNITS 1
#define GW_MAX_UNITS 64

struct game_wheel_config {
    uint8_t layer;
    int32_t units_per_notch;
};

struct game_wheel_data {
    int32_t units_per_notch;
};

static int gw_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                           uint32_t param2, struct zmk_input_processor_state *state) {
    const struct game_wheel_config *cfg = dev->config;
    const struct game_wheel_data *d = dev->data;

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (!zmk_keymap_layer_active(cfg->layer)) {
        if (state != NULL && state->remainder != NULL) {
            *state->remainder = 0;
        }
        return ZMK_INPUT_PROC_CONTINUE;
    }

    /* Games only need the vertical wheel, and diagonal finger drift was
     * producing stray horizontal ticks. Return STOP so the listener drops the
     * event (and its sync) without sending a horizontal wheel report. */
    if (event->code == INPUT_REL_HWHEEL) {
        event->value = 0;
        return ZMK_INPUT_PROC_STOP;
    }
    if (event->code != INPUT_REL_WHEEL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int32_t units = d->units_per_notch;
    if (units < GW_MIN_UNITS) {
        units = GW_MIN_UNITS;
    }

    int32_t total = event->value;
    if (state != NULL && state->remainder != NULL) {
        total += *state->remainder;
        int32_t notch_units = (total / units) * units;
        *state->remainder = (int16_t)(total - notch_units);
        event->value = (int16_t)notch_units;
    } else {
        event->value = (int16_t)((total / units) * units);
    }

    /* Not enough travel for a full notch yet: stop here so the listener does
     * not send an empty mouse report for this report window. */
    if (event->value == 0) {
        return ZMK_INPUT_PROC_STOP;
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static struct zmk_input_processor_driver_api gw_driver_api = {
    .handle_event = gw_handle_event,
};

static int gw_init(const struct device *dev) {
    struct game_wheel_data *d = dev->data;
    const struct game_wheel_config *cfg = dev->config;

    d->units_per_notch = CLAMP(cfg->units_per_notch, GW_MIN_UNITS, GW_MAX_UNITS);
    return 0;
}

#if IS_ENABLED(CONFIG_SHELL)
static int gw_shell_cmd(const struct shell *sh, size_t argc, char **argv) {
    const struct device *dev = DEVICE_DT_INST_GET(0);
    struct game_wheel_data *d;

    if (!device_is_ready(dev)) {
        return -ENODEV;
    }
    d = dev->data;

    if (argc >= 2) {
        int32_t units = (int32_t)strtol(argv[1], NULL, 10);
        if (units < GW_MIN_UNITS || units > GW_MAX_UNITS) {
            shell_error(sh, "units per notch must be %d..%d", GW_MIN_UNITS, GW_MAX_UNITS);
            return -EINVAL;
        }
        d->units_per_notch = units;
    }

    shell_print(sh, "game wheel: units per notch:%d (host smooth factor 16)",
                (int)d->units_per_notch);
    return 0;
}

SHELL_CMD_ARG_REGISTER(dabase_gamewheel, NULL,
                       "[<units per notch>]\n"
                       "  no argument: show the current gaming-layer notch size\n"
                       "  one value: set HID wheel units per full game notch\n"
                       "  default 16 = one 120-unit standard wheel click",
                       gw_shell_cmd, 1, 1);
#endif

#define GW_INST(n)                                                                                 \
    static const struct game_wheel_config gw_config_##n = {                                       \
        .layer = DT_INST_PROP_OR(n, game_layer, 4),                                                \
        .units_per_notch = DT_INST_PROP_OR(n, units_per_notch, 16),                                \
    };                                                                                             \
    static struct game_wheel_data gw_data_##n = {                                                  \
        .units_per_notch = DT_INST_PROP_OR(n, units_per_notch, 16),                                \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, gw_init, NULL, &gw_data_##n, &gw_config_##n, POST_KERNEL,             \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &gw_driver_api);

DT_INST_FOREACH_STATUS_OKAY(GW_INST)
