/*
 * Copyright (c) 2026 bakajaan
 *
 * SPDX-License-Identifier: MIT
 *
 * Pointer acceleration input processor.
 *
 * Small trackballs need two contradicting things: pixel-level precision when
 * the ball is rolled slowly and long travel when it is flicked. This processor
 * multiplies REL_X/REL_Y by a factor that depends on the pointer speed:
 *
 *   speed <= speed_low   -> min_percent
 *   speed >= speed_high  -> max_percent
 *   in between           -> smoothstep interpolation
 *
 * Speed is measured in counts/second on the values this processor receives,
 * once per input report (at the event carrying sync). The factor computed at
 * a report is used for the next report, which at sensor report rates is a few
 * milliseconds of lag and keeps X and Y of a report scaled identically.
 * Fractional output is carried over per axis so slow movement is not lost.
 */

#define DT_DRV_COMPAT zmk_input_processor_pointer_accel

#include <math.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <drivers/input_processor.h>

#if IS_ENABLED(CONFIG_ZMK_POINTER_ACCEL_SETTINGS)
#include <zmk/event_manager.h>
#include <cormoran/zmk/custom_settings.h>
#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
#include <zmk/studio/custom.h>
#endif
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#if IS_ENABLED(CONFIG_ZMK_POINTER_ACCEL_SETTINGS)
BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1,
             "zmk-feature-pointer-accel: runtime settings support exactly one instance");
#endif

/* A gap longer than this between reports starts a new movement. */
#define ACCEL_IDLE_RESET_MS 100

struct accel_params {
    bool enabled;
    int32_t min_percent;
    int32_t max_percent;
    int32_t speed_low;
    int32_t speed_high;
};

struct accel_config {
    struct accel_params defaults;
};

struct accel_data {
    struct accel_params params;
    float factor;       /* factor applied to the current report */
    float speed;        /* smoothed speed, counts/s */
    float rem_x, rem_y; /* fractional carry */
    int32_t report_dx, report_dy;
    int64_t last_report_ms;
};

static float accel_factor(const struct accel_params *p, float speed) {
    float lo = (float)p->min_percent / 100.0f;
    float hi = (float)p->max_percent / 100.0f;

    if (p->speed_high <= p->speed_low) {
        return speed >= (float)p->speed_low ? hi : lo;
    }
    if (speed <= (float)p->speed_low) {
        return lo;
    }
    if (speed >= (float)p->speed_high) {
        return hi;
    }
    float t = (speed - (float)p->speed_low) / (float)(p->speed_high - p->speed_low);
    t = t * t * (3.0f - 2.0f * t);
    return lo + (hi - lo) * t;
}

#if IS_ENABLED(CONFIG_ZMK_POINTER_ACCEL_SETTINGS)
static void accel_load_settings(struct accel_data *data);
#endif

static int accel_handle_event(const struct device *dev, struct input_event *event,
                              uint32_t param1, uint32_t param2,
                              struct zmk_input_processor_state *state) {
    struct accel_data *data = dev->data;

    if (event->type != INPUT_EV_REL ||
        (event->code != INPUT_REL_X && event->code != INPUT_REL_Y)) {
        return ZMK_INPUT_PROC_CONTINUE;
    }
    if (!data->params.enabled) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int64_t now = k_uptime_get();
    if (now - data->last_report_ms > ACCEL_IDLE_RESET_MS) {
        /* New movement: start slow and drop stale fractions. */
        data->speed = 0.0f;
        data->factor = accel_factor(&data->params, 0.0f);
        data->rem_x = 0.0f;
        data->rem_y = 0.0f;
        data->report_dx = 0;
        data->report_dy = 0;
        data->last_report_ms = now;
    }

    int32_t in = event->value;
    float *rem = (event->code == INPUT_REL_X) ? &data->rem_x : &data->rem_y;

    if (event->code == INPUT_REL_X) {
        data->report_dx += in;
    } else {
        data->report_dy += in;
    }

    float scaled = (float)in * data->factor + *rem;
    int32_t out = (int32_t)scaled; /* truncate toward zero */
    *rem = scaled - (float)out;
    out = CLAMP(out, INT16_MIN, INT16_MAX);
    event->value = out;

    if (event->sync) {
        int64_t dt = now - data->last_report_ms;
        if (dt < 1) {
            dt = 1;
        }
        float dist = sqrtf((float)data->report_dx * (float)data->report_dx +
                           (float)data->report_dy * (float)data->report_dy);
        float inst = dist * 1000.0f / (float)dt;
        /* Light smoothing so single noisy reports do not jerk the factor. */
        data->speed = data->speed * 0.4f + inst * 0.6f;
        data->factor = accel_factor(&data->params, data->speed);
        data->report_dx = 0;
        data->report_dy = 0;
        data->last_report_ms = now;
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static const struct zmk_input_processor_driver_api accel_driver_api = {
    .handle_event = accel_handle_event,
};

static int accel_init(const struct device *dev) {
    const struct accel_config *cfg = dev->config;
    struct accel_data *data = dev->data;

    data->params = cfg->defaults;
    data->factor = accel_factor(&data->params, 0.0f);
    return 0;
}

/* ------------------------------------------------------------------------- */
/* Runtime settings (zmk-feature-custom-settings, subsystem "ptr_accel")      */
/* ------------------------------------------------------------------------- */

#if IS_ENABLED(CONFIG_ZMK_POINTER_ACCEL_SETTINGS)

#define ACCEL_SUBSYSTEM_ID "ptr_accel"

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
static bool ptr_accel_rpc_handle_request(const zmk_custom_CallRequest *req,
                                         pb_callback_t *encode_response);

static struct zmk_rpc_custom_subsystem_meta ptr_accel_meta = {
    ZMK_RPC_CUSTOM_SUBSYSTEM_UI_URLS("https://github.com/lionexile-cpu/zmk-feature-pointer-accel"),
    .security = ZMK_STUDIO_RPC_HANDLER_UNSECURED,
};

/* Exists only so the generic custom-settings RPC can resolve the id. */
ZMK_RPC_CUSTOM_SUBSYSTEM(ptr_accel, &ptr_accel_meta, ptr_accel_rpc_handle_request);

static bool ptr_accel_rpc_handle_request(const zmk_custom_CallRequest *req,
                                         pb_callback_t *encode_response) {
    ARG_UNUSED(req);
    ARG_UNUSED(encode_response);
    return false;
}
#endif

#define ACCEL_INST DT_DRV_INST(0)

#define ACCEL_DEFINE_INT(name, default_value, min, max)                                            \
    ZMK_CUSTOM_SETTING_DEFINE_WITH_CONSTRAINTS(                                                    \
        accel_setting_##name, ACCEL_SUBSYSTEM_ID, #name, ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,      \
        ZMK_CUSTOM_SETTING_VALUE_INT32(default_value),                                             \
        ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC, ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,     \
        ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE, ZMK_CUSTOM_SETTING_RANGE_INT32(min, max))

ZMK_CUSTOM_SETTING_DEFINE(accel_setting_enabled, ACCEL_SUBSYSTEM_ID, "enabled",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_BOOL,
                          ZMK_CUSTOM_SETTING_VALUE_BOOL(!DT_PROP(ACCEL_INST, start_disabled)),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE, ZMK_CUSTOM_SETTING_NO_CONSTRAINT);
ACCEL_DEFINE_INT(min_percent, DT_PROP(ACCEL_INST, min_percent), 10, 1000);
ACCEL_DEFINE_INT(max_percent, DT_PROP(ACCEL_INST, max_percent), 10, 2000);
ACCEL_DEFINE_INT(speed_low, DT_PROP(ACCEL_INST, speed_low), 0, 100000);
ACCEL_DEFINE_INT(speed_high, DT_PROP(ACCEL_INST, speed_high), 0, 100000);

static struct accel_data *accel_instance_data;

static void accel_read_int(const struct zmk_custom_setting *setting, int32_t *out) {
    int32_t value;
    if (zmk_custom_setting_get_int32(setting, &value) == 0) {
        *out = value;
    }
}

static void accel_load_settings(struct accel_data *data) {
    struct accel_params p = data->params;
    bool enabled;

    if (zmk_custom_setting_get_bool(&accel_setting_enabled, &enabled) == 0) {
        p.enabled = enabled;
    }
    accel_read_int(&accel_setting_min_percent, &p.min_percent);
    accel_read_int(&accel_setting_max_percent, &p.max_percent);
    accel_read_int(&accel_setting_speed_low, &p.speed_low);
    accel_read_int(&accel_setting_speed_high, &p.speed_high);

    data->params = p;
    data->factor = accel_factor(&p, data->speed);
    LOG_INF("pointer accel: enabled=%d %d%%..%d%% at %d..%d counts/s", p.enabled,
            p.min_percent, p.max_percent, p.speed_low, p.speed_high);
}

static int accel_settings_listener(const zmk_event_t *eh) {
    if (!accel_instance_data) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    const struct zmk_custom_setting_changed *ev = as_zmk_custom_setting_changed(eh);
    if (ev && ev->setting && ev->setting != &accel_setting_enabled &&
        ev->setting != &accel_setting_min_percent && ev->setting != &accel_setting_max_percent &&
        ev->setting != &accel_setting_speed_low && ev->setting != &accel_setting_speed_high) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    accel_load_settings(accel_instance_data);
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pointer_accel_settings, accel_settings_listener);
ZMK_SUBSCRIPTION(pointer_accel_settings, zmk_custom_setting_changed);
ZMK_SUBSCRIPTION(pointer_accel_settings, zmk_custom_settings_initialized);

#define ACCEL_REGISTER_DATA(n) accel_instance_data = dev->data;
#else
#define ACCEL_REGISTER_DATA(n)
#endif /* CONFIG_ZMK_POINTER_ACCEL_SETTINGS */

#define ACCEL_INST_DEFINE(n)                                                                       \
    static struct accel_data accel_data_##n;                                                       \
    static const struct accel_config accel_config_##n = {                                          \
        .defaults =                                                                                \
            {                                                                                      \
                .enabled = !DT_INST_PROP(n, start_disabled),                                       \
                .min_percent = DT_INST_PROP(n, min_percent),                                       \
                .max_percent = DT_INST_PROP(n, max_percent),                                       \
                .speed_low = DT_INST_PROP(n, speed_low),                                           \
                .speed_high = DT_INST_PROP(n, speed_high),                                         \
            },                                                                                     \
    };                                                                                             \
    static int accel_init_##n(const struct device *dev) {                                          \
        ACCEL_REGISTER_DATA(n)                                                                     \
        return accel_init(dev);                                                                    \
    }                                                                                              \
    DEVICE_DT_INST_DEFINE(n, accel_init_##n, NULL, &accel_data_##n, &accel_config_##n,             \
                          POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &accel_driver_api);

DT_INST_FOREACH_STATUS_OKAY(ACCEL_INST_DEFINE)

#endif /* DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT) */
