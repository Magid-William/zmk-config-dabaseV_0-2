/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * dabase_v2: speed-based power curve for the TPS43's 1:1 pointer deltas.
 *
 * On normal layers the pad is a plain 1:1 trackpad: the driver multiplies the
 * contact's count delta by `sensitivity` and reports it, with no acceleration.
 * That is what makes it feel floaty - the cursor speed is exactly the finger
 * speed, so precision and crossing the screen pull against each other.
 *
 * This processor runs in the pad listener's default chain on the split central
 * (the dongle) and gives the deltas a laptop-trackpad response:
 *
 *   gain(v) = clamp((v / reference-speed) ^ (exponent - 1), min-gain, max-gain)
 *
 * so out = in * gain and out is proportional to v^exponent. v is the finger
 * speed in pad counts per second, measured from the raw frame the pad just
 * sent. Below reference-speed the gain sits at min-gain (1.0 = the untouched
 * 1:1 feel, for precision work); above it the gain climbs with speed up to
 * max-gain. exponent = 1.0 (Q8.8 256) is the identity curve, so turning the
 * feature off is just that one value.
 *
 * Speed is measured per frame as mag(dx, dy) / dt, and one gain is applied to
 * both axes, so the direction of the movement is never distorted. The gain
 * used for a frame is the one measured at the end of the previous frame:
 * REL_X arrives before REL_Y, and a report of lag (~8 ms at the pad's
 * report-rate-active = 8) is far below the perception threshold. That keeps
 * the processor stateless with respect to the event pair - no buffering, no
 * re-injection, no STOP.
 *
 * Layers listed in `bypass-layers` are left untouched. Those are the velocity
 * layers (scroll/volume), where tp_abs_pointer already accelerates from the
 * absolute position; a second curve there would compound the gain.
 */

#define DT_DRV_COMPAT dabase_pointer_power_curve

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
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

/* A gap longer than this means a new contact (or a stalled split link): the
 * next frame restarts the measurement instead of inheriting the previous
 * stroke's speed. */
#define PPC_RESET_MS 60

/* Frame time clamp. Below 1 ms the speed divides by zero; above 40 ms the pad
 * has stalled and the interval is not a real sampling period. */
#define PPC_MIN_DT_MS 1
#define PPC_MAX_DT_MS 40

/* Newest frame's weight in the speed estimate: 1/2, so the gain follows a
 * flick within two reports (~16 ms) while a single spike cannot slam it to
 * the ceiling. */
#define PPC_SPEED_WEIGHT 0.5f

#define PPC_Q8_ONE 256

struct ppc_config {
    const int *bypass_layers;
    size_t bypass_layers_len;
    uint32_t reference_speed; /* counts/s at which the gain is exactly 1.0 */
    uint32_t exponent;        /* Q8.8, 256 = 1.0 = identity */
    uint32_t min_gain;        /* Q8.8 */
    uint32_t max_gain;        /* Q8.8 */
};

struct ppc_data {
    const struct ppc_config *config;

    /* raw deltas of the frame being assembled */
    int32_t frame_dx;
    int64_t frame_ms;

    int64_t last_ms;
    float speed; /* counts/s, smoothed */
    float gain;  /* applied to the *next* frame */

    float rem_x;
    float rem_y;

    /* live-tunable copies of the config */
    uint32_t reference_speed;
    uint32_t exponent;
    uint32_t min_gain;
    uint32_t max_gain;
};

static bool ppc_bypassed(const struct ppc_data *d) {
    for (size_t i = 0; i < d->config->bypass_layers_len; i++) {
        if (zmk_keymap_layer_active((uint8_t)d->config->bypass_layers[i])) {
            return true;
        }
    }
    return false;
}

static void ppc_reset(struct ppc_data *d) {
    d->frame_dx = 0;
    d->frame_ms = 0;
    d->speed = 0.0f;
    d->rem_x = 0.0f;
    d->rem_y = 0.0f;
    d->gain = (float)d->min_gain / (float)PPC_Q8_ONE;
}

static float ppc_gain_for_speed(const struct ppc_data *d, float speed) {
    float min_gain = (float)d->min_gain / (float)PPC_Q8_ONE;
    float max_gain = (float)d->max_gain / (float)PPC_Q8_ONE;
    float gain;

    if (d->exponent == PPC_Q8_ONE || d->reference_speed == 0) {
        return 1.0f;
    }
    if (speed <= 0.0f) {
        return min_gain;
    }

    gain = powf(speed / (float)d->reference_speed,
                ((float)d->exponent - (float)PPC_Q8_ONE) / (float)PPC_Q8_ONE);

    if (gain < min_gain) {
        gain = min_gain;
    } else if (gain > max_gain) {
        gain = max_gain;
    }
    return gain;
}

/* Scale one axis, carrying the sub-count remainder so a gain below 1.0 does
 * not truncate slow movement to nothing. */
static int32_t ppc_apply(struct ppc_data *d, int32_t value, float *rem) {
    float out = (float)value * d->gain + *rem;
    int32_t whole = (int32_t)out;

    *rem = out - (float)whole;
    return whole;
}

static int ppc_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                            uint32_t param2, struct zmk_input_processor_state *state) {
    struct ppc_data *d = dev->data;
    int64_t now = k_uptime_get();

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type != INPUT_EV_REL ||
        (event->code != INPUT_REL_X && event->code != INPUT_REL_Y)) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (ppc_bypassed(d)) {
        ppc_reset(d);
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (now - d->last_ms > PPC_RESET_MS) {
        ppc_reset(d);
    }

    if (event->code == INPUT_REL_X) {
        d->frame_dx = event->value;
        d->frame_ms = now;

        event->value = ppc_apply(d, event->value, &d->rem_x);
        return ZMK_INPUT_PROC_CONTINUE;
    }

    /* INPUT_REL_Y closes the frame. Speed has to be measured from the raw
     * values, so capture dy before it is scaled. */
    int32_t raw_y = event->value;

    event->value = ppc_apply(d, raw_y, &d->rem_y);

    if (d->frame_ms != 0) {
        int64_t dt = now - d->frame_ms;
        float v;

        if (dt < PPC_MIN_DT_MS) {
            dt = PPC_MIN_DT_MS;
        } else if (dt > PPC_MAX_DT_MS) {
            dt = PPC_MAX_DT_MS;
        }

        v = sqrtf((float)d->frame_dx * (float)d->frame_dx + (float)raw_y * (float)raw_y) *
            1000.0f / (float)dt;

        d->speed += (v - d->speed) * PPC_SPEED_WEIGHT;
        d->gain = ppc_gain_for_speed(d, d->speed);

        LOG_DBG("v=%d gain=%d/256", (int)v, (int)(d->gain * (float)PPC_Q8_ONE));
    }

    d->last_ms = now;
    d->frame_ms = 0;
    return ZMK_INPUT_PROC_CONTINUE;
}

static int ppc_init(const struct device *dev) {
    struct ppc_data *d = dev->data;

    d->reference_speed = d->config->reference_speed;
    d->exponent = d->config->exponent;
    d->min_gain = d->config->min_gain;
    d->max_gain = d->config->max_gain;

    ppc_reset(d);
    return 0;
}

static struct zmk_input_processor_driver_api ppc_api = {
    .handle_event = ppc_handle_event,
};

#if IS_ENABLED(CONFIG_SHELL)
static void ppc_retune(struct ppc_data *d) { d->gain = ppc_gain_for_speed(d, d->speed); }

static int ppc_shell_status(const struct shell *sh, size_t argc, char **argv) {
    struct ppc_data *d = DEVICE_DT_INST_GET(0)->data;

    shell_print(sh, "speed:%u/s  gain:%u/256  %s", (unsigned int)d->speed,
                (unsigned int)(d->gain * (float)PPC_Q8_ONE + 0.5f),
                d->exponent == PPC_Q8_ONE ? "OFF" : "on");
    shell_print(sh, "reference:%u/s  exponent:%u/256  min:%u/256  max:%u/256",
                (unsigned int)d->reference_speed, (unsigned int)d->exponent,
                (unsigned int)d->min_gain, (unsigned int)d->max_gain);
    shell_print(sh, "bypass layers (%d):", (int)d->config->bypass_layers_len);
    for (size_t i = 0; i < d->config->bypass_layers_len; i++) {
        shell_print(sh, "  layer %d active:%d", d->config->bypass_layers[i],
                    zmk_keymap_layer_active((uint8_t)d->config->bypass_layers[i]));
    }
    return 0;
}

static int ppc_shell_exponent(const struct shell *sh, size_t argc, char **argv) {
    struct ppc_data *d = DEVICE_DT_INST_GET(0)->data;
    uint32_t v = (uint32_t)strtoul(argv[1], NULL, 10);

    if (v < PPC_Q8_ONE || v > 1024) {
        shell_error(sh, "exponent must be 256 (1.0, off) .. 1024 (4.0), Q8.8");
        return -EINVAL;
    }
    d->exponent = v;
    ppc_retune(d);
    shell_print(sh, "exponent: %u/256", (unsigned int)d->exponent);
    return 0;
}

static int ppc_shell_reference(const struct shell *sh, size_t argc, char **argv) {
    struct ppc_data *d = DEVICE_DT_INST_GET(0)->data;
    uint32_t v = (uint32_t)strtoul(argv[1], NULL, 10);

    if (v < 100 || v > 20000) {
        shell_error(sh, "reference must be 100..20000 counts/s");
        return -EINVAL;
    }
    d->reference_speed = v;
    ppc_retune(d);
    shell_print(sh, "reference: %u counts/s", (unsigned int)d->reference_speed);
    return 0;
}

static int ppc_shell_min(const struct shell *sh, size_t argc, char **argv) {
    struct ppc_data *d = DEVICE_DT_INST_GET(0)->data;
    uint32_t v = (uint32_t)strtoul(argv[1], NULL, 10);

    if (v < 64 || v > 1024) {
        shell_error(sh, "min must be 64..1024 Q8.8");
        return -EINVAL;
    }
    d->min_gain = v;
    ppc_retune(d);
    shell_print(sh, "min: %u/256", (unsigned int)d->min_gain);
    return 0;
}

static int ppc_shell_max(const struct shell *sh, size_t argc, char **argv) {
    struct ppc_data *d = DEVICE_DT_INST_GET(0)->data;
    uint32_t v = (uint32_t)strtoul(argv[1], NULL, 10);

    if (v < PPC_Q8_ONE || v > 2048) {
        shell_error(sh, "max must be 256..2048 Q8.8");
        return -EINVAL;
    }
    d->max_gain = v;
    ppc_retune(d);
    shell_print(sh, "max: %u/256", (unsigned int)d->max_gain);
    return 0;
}

static int ppc_shell_off(const struct shell *sh, size_t argc, char **argv) {
    struct ppc_data *d = DEVICE_DT_INST_GET(0)->data;

    d->exponent = PPC_Q8_ONE;
    ppc_retune(d);
    shell_print(sh, "curve off (1:1)");
    return 0;
}

static int ppc_shell_on(const struct shell *sh, size_t argc, char **argv) {
    struct ppc_data *d = DEVICE_DT_INST_GET(0)->data;

    d->exponent = d->config->exponent;
    ppc_retune(d);
    shell_print(sh, "curve on, exponent %u/256", (unsigned int)d->exponent);
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
    ppc_sub,
    SHELL_CMD(status, NULL, "Show speed, gain and parameters", ppc_shell_status),
    SHELL_CMD_ARG(exponent, NULL, "<q8.8> 256 = 1.0 = off", ppc_shell_exponent, 2, 0),
    SHELL_CMD_ARG(reference, NULL, "<counts/s> speed where gain is 1.0", ppc_shell_reference, 2, 0),
    SHELL_CMD_ARG(min, NULL, "<q8.8> gain at low speed", ppc_shell_min, 2, 0),
    SHELL_CMD_ARG(max, NULL, "<q8.8> gain ceiling", ppc_shell_max, 2, 0),
    SHELL_CMD(off, NULL, "Bypass the curve (1:1)", ppc_shell_off),
    SHELL_CMD(on, NULL, "Restore the devicetree exponent", ppc_shell_on),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(power_curve, &ppc_sub, "TPS43 pointer power curve tuning", NULL);
#endif

#define PPC_LAYER_IDX(i, n) DT_INST_PROP_BY_IDX(n, bypass_layers, i)

#define PPC_INST(n)                                                                                \
    static const int ppc_bypass_##n[] = {                                                          \
        LISTIFY(DT_INST_PROP_LEN(n, bypass_layers), PPC_LAYER_IDX, (, ), n)};                       \
    static const struct ppc_config ppc_config_##n = {                                              \
        .bypass_layers = ppc_bypass_##n,                                                           \
        .bypass_layers_len = DT_INST_PROP_LEN(n, bypass_layers),                                   \
        .reference_speed = DT_INST_PROP(n, reference_speed),                                       \
        .exponent = DT_INST_PROP(n, exponent),                                                     \
        .min_gain = DT_INST_PROP(n, min_gain),                                                     \
        .max_gain = DT_INST_PROP(n, max_gain),                                                     \
    };                                                                                             \
    static struct ppc_data ppc_data_##n = {.config = &ppc_config_##n};                             \
    DEVICE_DT_INST_DEFINE(n, ppc_init, NULL, &ppc_data_##n, &ppc_config_##n, POST_KERNEL,          \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ppc_api);

DT_INST_FOREACH_STATUS_OKAY(PPC_INST)
