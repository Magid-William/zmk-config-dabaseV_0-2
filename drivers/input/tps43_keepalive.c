/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * dabase_v2: keep the right half awake while the gaming layer is active.
 *
 * The TPS43 rail policy cuts VCC when ZMK reports idle, and the right half's
 * own deep-sleep timeout would power it off after a long idle stretch. The
 * keymap layer state only exists on the split central, so a central listener
 * broadcasts the tpkeep behavior immediately when layer 4 activates and then
 * every 10 s while it stays active. The right half turns each invocation into
 * the same harmless unused-position pulse that the pad's TTP wake input
 * already uses: ZMK's activity timer is reset without emitting any HID event.
 *
 * No keepalive is sent when layer 4 is inactive. If the split link drops,
 * keepalives stop too, so the right half falls back to the normal idle/rail
 * policy rather than holding VCC forever.
 */

#define DT_DRV_COMPAT dabase_behavior_tp_keepalive

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <drivers/behavior.h>
#include <zmk/behavior.h>
#include <zmk/event_manager.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/keymap.h>

LOG_MODULE_REGISTER(dabase_tp_keepalive, CONFIG_ZMK_LOG_LEVEL);

#define KEEPALIVE_LAYER 4
/* Under both the right half's 60 s idle timeout and ZMK's 30 s default
 * used by the standalone right build, with room for delayed split traffic. */
#define KEEPALIVE_PERIOD_MS 10000
#define KEEPALIVE_RELEASE_MS 5
/* Right-half position 47 is unpopulated and transparent on every layer. */
#define KEEPALIVE_POSITION 47

#if IS_ENABLED(CONFIG_INPUT_TPS43)
static struct k_work_delayable keepalive_release_work;

static void keepalive_release_handler(struct k_work *work) {
    ARG_UNUSED(work);

    raise_zmk_position_state_changed(
        (struct zmk_position_state_changed){.source = ZMK_POSITION_STATE_CHANGE_SOURCE_LOCAL,
                                            .state = false,
                                            .position = KEEPALIVE_POSITION,
                                            .timestamp = k_uptime_get()});
}

static void keepalive_pulse_activity(void) {
    raise_zmk_position_state_changed(
        (struct zmk_position_state_changed){.source = ZMK_POSITION_STATE_CHANGE_SOURCE_LOCAL,
                                            .state = true,
                                            .position = KEEPALIVE_POSITION,
                                            .timestamp = k_uptime_get()});
    k_work_reschedule(&keepalive_release_work, K_MSEC(KEEPALIVE_RELEASE_MS));
}
#endif /* CONFIG_INPUT_TPS43 */

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
static struct k_work_delayable keepalive_work;
static bool keepalive_armed;

static void keepalive_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    if (!keepalive_armed || !zmk_keymap_layer_active(KEEPALIVE_LAYER)) {
        keepalive_armed = false;
        return;
    }

    const struct zmk_behavior_binding binding = {
        .behavior_dev = DEVICE_DT_NAME(DT_NODELABEL(tpkeep)),
        .param1 = 0,
        .param2 = 0,
    };
    const struct zmk_behavior_binding_event event = {
        .layer = KEEPALIVE_LAYER,
        .position = KEEPALIVE_POSITION,
        .timestamp = k_uptime_get(),
        .source = ZMK_POSITION_STATE_CHANGE_SOURCE_LOCAL,
    };

    int err = zmk_behavior_invoke_binding(&binding, event, true);
    if (err < 0) {
        LOG_DBG("keepalive broadcast failed: %d", err);
    }

    if (keepalive_armed) {
        k_work_reschedule(&keepalive_work, K_MSEC(KEEPALIVE_PERIOD_MS));
    }
}

static int keepalive_layer_listener(const zmk_event_t *eh) {
    const struct zmk_layer_state_changed *ev = as_zmk_layer_state_changed(eh);
    if (ev == NULL || ev->layer != KEEPALIVE_LAYER) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    bool active = zmk_keymap_layer_active(KEEPALIVE_LAYER);
    if (active && !keepalive_armed) {
        keepalive_armed = true;
        LOG_INF("gaming layer active: holding pad rail awake every %d ms",
                KEEPALIVE_PERIOD_MS);
        /* Pulse immediately so a pad that was already idle powers back up
         * now, then repeat under the idle timeout for as long as layer 4
         * remains active. */
        k_work_reschedule(&keepalive_work, K_NO_WAIT);
    } else if (!active && keepalive_armed) {
        keepalive_armed = false;
        k_work_cancel_delayable(&keepalive_work);
        LOG_INF("gaming layer inactive: normal pad idle policy restored");
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(dabase_tp_keepalive_layer, keepalive_layer_listener);
ZMK_SUBSCRIPTION(dabase_tp_keepalive_layer, zmk_layer_state_changed);
#endif /* CONFIG_ZMK_SPLIT_ROLE_CENTRAL */

static int keepalive_binding_pressed(struct zmk_behavior_binding *binding,
                                     struct zmk_behavior_binding_event event) {
    ARG_UNUSED(binding);
    ARG_UNUSED(event);

#if IS_ENABLED(CONFIG_INPUT_TPS43)
    keepalive_pulse_activity();
#endif

    return ZMK_BEHAVIOR_OPAQUE;
}

static int keepalive_binding_released(struct zmk_behavior_binding *binding,
                                      struct zmk_behavior_binding_event event) {
    ARG_UNUSED(binding);
    ARG_UNUSED(event);

    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api keepalive_behavior_driver_api = {
    .binding_pressed = keepalive_binding_pressed,
    .binding_released = keepalive_binding_released,
    .locality = BEHAVIOR_LOCALITY_GLOBAL,
};

BEHAVIOR_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,
                        &keepalive_behavior_driver_api);

static int keepalive_init(void) {
#if IS_ENABLED(CONFIG_INPUT_TPS43)
    k_work_init_delayable(&keepalive_release_work, keepalive_release_handler);
#endif

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    k_work_init_delayable(&keepalive_work, keepalive_work_handler);
#endif

    return 0;
}

SYS_INIT(keepalive_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
