/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * dabase_v2: multi-instance clone of upstream's
 * zmk,input-processor-temp-layer.
 *
 * Upstream (pinned ac7f75b8) handles events per instance, but its
 * activation path is single-instance: layer actions go through one shared
 * message queue and the worker callback hardcodes DEVICE_DT_INST_GET(0)'s
 * data, so a second node would activate/deactivate whatever layer
 * instance 0 last saw. The dongle needs one temp layer per pad (right pad
 * -> layer 5, left pad -> layer 9) so each thumb cluster only becomes
 * mouse buttons while its own pad is touched.
 *
 * This fork keeps upstream's structure (msgq + workqueue for the actual
 * layer switch, delayable work for the idle timeout, layer_state_changed
 * reconciliation) but gives every instance its own queue, works, mutex
 * and state. The upstream-only options this board never used
 * (require-prior-idle-ms, excluded-positions and their position/keycode
 * listeners) are dropped.
 */

#define DT_DRV_COMPAT dabase_tp_temp_layer

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <drivers/input_processor.h>
#include <zephyr/logging/log.h>
#include <zmk/keymap.h>
#include <zmk/events/layer_state_changed.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define MAX_LAYERS ZMK_KEYMAP_LAYERS_LEN
#define TP_TEMP_LAYER_MAX_ACTION_EVENTS 4

struct tp_temp_layer_config {
    /* No devicetree properties today; kept so instances follow the same
     * shape as the other dabase processors. */
    int32_t unused;
};

struct tp_temp_layer_state {
    uint8_t toggle_layer;
    bool is_active;
};

struct tp_temp_layer_action {
    uint8_t layer;
    bool activate;
};

struct tp_temp_layer_data {
    struct k_mutex lock;
    struct tp_temp_layer_state state;
    struct k_msgq *msgq;
    struct k_work action_work;
    struct k_work_delayable disable_work;
};

static void tp_temp_update_layer_state(struct tp_temp_layer_data *data, bool activate) {
    if (data->state.is_active == activate) {
        return;
    }

    data->state.is_active = activate;
    if (activate) {
        zmk_keymap_layer_activate(data->state.toggle_layer, false);
        LOG_DBG("Layer %d activated", data->state.toggle_layer);
    } else {
        zmk_keymap_layer_deactivate(data->state.toggle_layer, false);
        LOG_DBG("Layer %d deactivated", data->state.toggle_layer);
    }
}

static void tp_temp_action_work_cb(struct k_work *work) {
    struct tp_temp_layer_data *data = CONTAINER_OF(work, struct tp_temp_layer_data, action_work);

    int ret = k_mutex_lock(&data->lock, K_FOREVER);
    if (ret < 0) {
        LOG_ERR("Error locking for updating %d", ret);
        return;
    }

    struct tp_temp_layer_action action;

    while (k_msgq_get(data->msgq, &action, K_MSEC(10)) >= 0) {
        if (!action.activate) {
            if (zmk_keymap_layer_active(action.layer)) {
                tp_temp_update_layer_state(data, false);
            }
        } else {
            tp_temp_update_layer_state(data, true);
        }
    }

    k_mutex_unlock(&data->lock);
}

static void tp_temp_disable_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct tp_temp_layer_data *data =
        CONTAINER_OF(dwork, struct tp_temp_layer_data, disable_work);

    int ret = k_mutex_lock(&data->lock, K_FOREVER);
    if (ret < 0) {
        return;
    }
    uint8_t layer = data->state.toggle_layer;
    k_mutex_unlock(&data->lock);

    struct tp_temp_layer_action action = {.layer = layer, .activate = false};

    ret = k_msgq_put(data->msgq, &action, K_MSEC(10));
    if (ret == 0) {
        k_work_submit(&data->action_work);
    }
}

static int tp_temp_handle_layer_state_changed(const struct device *dev, const zmk_event_t *eh) {
    struct tp_temp_layer_data *data = (struct tp_temp_layer_data *)dev->data;

    int ret = k_mutex_lock(&data->lock, K_FOREVER);
    if (ret < 0) {
        return ret;
    }
    if (!zmk_keymap_layer_active(zmk_keymap_layer_index_to_id(data->state.toggle_layer))) {
        LOG_DBG("Deactivating layer that was activated by this processor");
        data->state.is_active = false;
        k_work_cancel_delayable(&data->disable_work);
    }
    ret = k_mutex_unlock(&data->lock);
    if (ret < 0) {
        return ret;
    }

    return ZMK_EV_EVENT_BUBBLE;
}

static int tp_temp_state_changed_dispatcher(const struct device *dev, const zmk_event_t *eh) {
    if (as_zmk_layer_state_changed(eh) != NULL) {
        return tp_temp_handle_layer_state_changed(dev, eh);
    }

    return ZMK_EV_EVENT_BUBBLE;
}

#define TP_TEMP_DISPATCH_EVENT(inst)                                                               \
    {                                                                                              \
        int err = tp_temp_state_changed_dispatcher(DEVICE_DT_INST_GET(inst), eh);                  \
        if (err < 0) {                                                                             \
            return err;                                                                            \
        }                                                                                          \
    }

static int tp_temp_handle_event_dispatcher(const zmk_event_t *eh) {
    DT_INST_FOREACH_STATUS_OKAY(TP_TEMP_DISPATCH_EVENT)

    return 0;
}

ZMK_LISTENER(tp_temp_layer_processor, tp_temp_handle_event_dispatcher);
ZMK_SUBSCRIPTION(tp_temp_layer_processor, zmk_layer_state_changed);

static int tp_temp_handle_event(const struct device *dev, struct input_event *event,
                                uint32_t param1, uint32_t param2,
                                struct zmk_input_processor_state *state) {
    ARG_UNUSED(event);
    ARG_UNUSED(state);

    if (param1 >= MAX_LAYERS) {
        LOG_ERR("Invalid layer index: %d", param1);
        return -EINVAL;
    }

    struct tp_temp_layer_data *data = (struct tp_temp_layer_data *)dev->data;

    int ret = k_mutex_lock(&data->lock, K_FOREVER);
    if (ret < 0) {
        return ret;
    }

    data->state.toggle_layer = param1;

    if (!data->state.is_active) {
        struct tp_temp_layer_action action = {.layer = param1, .activate = true};

        ret = k_msgq_put(data->msgq, &action, K_MSEC(10));
        if (ret < 0) {
            LOG_ERR("Failed to enqueue action to enable layer %d (%d)", param1, ret);
        } else {
            k_work_submit(&data->action_work);
        }
    }

    if (param2 > 0) {
        k_work_reschedule(&data->disable_work, K_MSEC(param2));
    }

    k_mutex_unlock(&data->lock);

    return ZMK_INPUT_PROC_CONTINUE;
}

static int tp_temp_init(const struct device *dev) {
    struct tp_temp_layer_data *data = (struct tp_temp_layer_data *)dev->data;

    k_mutex_init(&data->lock);
    k_work_init(&data->action_work, tp_temp_action_work_cb);
    k_work_init_delayable(&data->disable_work, tp_temp_disable_work_cb);

    return 0;
}

static const struct zmk_input_processor_driver_api tp_temp_driver_api = {
    .handle_event = tp_temp_handle_event,
};

#define TP_TEMP_LAYER_INST(n)                                                                      \
    K_MSGQ_DEFINE(tp_temp_layer_msgq_##n, sizeof(struct tp_temp_layer_action),                     \
                  TP_TEMP_LAYER_MAX_ACTION_EVENTS, 4);                                             \
    static struct tp_temp_layer_data tp_temp_layer_data_##n = {                                    \
        .msgq = &tp_temp_layer_msgq_##n,                                                           \
    };                                                                                             \
    static const struct tp_temp_layer_config tp_temp_layer_config_##n = {};                        \
    DEVICE_DT_INST_DEFINE(n, tp_temp_init, NULL, &tp_temp_layer_data_##n,                          \
                          &tp_temp_layer_config_##n, POST_KERNEL,                                  \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &tp_temp_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TP_TEMP_LAYER_INST)
