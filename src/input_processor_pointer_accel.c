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
 * as the distance travelled over the last 60 ms (updated at each report). The factor computed at
 * a report is used for the next report, which at sensor report rates is a few
 * milliseconds of lag and keeps X and Y of a report scaled identically.
 * Fractional output is carried over per axis so slow movement is not lost.
 *
 * Scroll (REL_WHEEL/REL_HWHEEL, e.g. produced by a scroll layer earlier in the
 * chain) gets its own acceleration curve (scroll-* properties) and optional
 * inertia: when the ball stops after a fast flick, scrolling keeps going and
 * slows down smoothly. Touching the ball again or pressing any key stops it.
 */

#define DT_DRV_COMPAT zmk_input_processor_pointer_accel

#include <math.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <drivers/input_processor.h>
#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/hid.h>
#include <zmk/endpoints.h>

#if IS_ENABLED(CONFIG_ZMK_POINTER_ACCEL_SETTINGS)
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
/* No scroll report for this long = the ball has stopped (inertia may start). */
#define SCROLL_RELEASE_MS 40
/* Inertia looks at the fastest scroll within this window before the stop. */
#define SCROLL_PEAK_WINDOW_MS 120
#define SCROLL_COAST_TICK_MS 15
#define SCROLL_COAST_MAX_MS 4000
/* Coasting ends below this speed (output units/s, 16 units = 1 wheel notch). */
#define SCROLL_COAST_STOP_SPEED 24.0f

struct accel_params {
    bool enabled;
    int32_t min_percent;
    int32_t max_percent;
    int32_t speed_low;
    int32_t speed_high;
    bool scroll_enabled;
    int32_t scroll_min_percent;
    int32_t scroll_max_percent;
    int32_t scroll_speed_low;
    int32_t scroll_speed_high;
    /* Inertia: speed kept per 100 ms while coasting (%); 0 disables. */
    int32_t scroll_inertia;
    /* Inertia only starts after a scroll at least this fast (units/s, input side). */
    int32_t scroll_inertia_speed;
};

struct accel_config {
    struct accel_params defaults;
};

/*
 * Speed over a sliding time window (SPEED_BUCKETS x SPEED_BUCKET_MS) instead of
 * per report: report timing jitters (two reports 1 ms apart, a quantized 2 after
 * a run of 0s...), and dividing one report's distance by its own tiny interval
 * produced bogus speed spikes that kicked in full acceleration (and scroll
 * inertia) while moving slowly.
 */
#define SPEED_BUCKET_MS 10
#define SPEED_BUCKETS 6
#define SPEED_WINDOW_MS (SPEED_BUCKET_MS * SPEED_BUCKETS)

struct speed_window {
    int64_t slot[SPEED_BUCKETS]; /* now / SPEED_BUCKET_MS of each bucket */
    float dist[SPEED_BUCKETS];
    float out_a[SPEED_BUCKETS]; /* signed output per axis (scroll velocity) */
    float out_b[SPEED_BUCKETS];
};

static void speed_window_reset(struct speed_window *w) { memset(w, 0, sizeof(*w)); }

static void speed_window_add(struct speed_window *w, int64_t now, float dist, float out_a,
                             float out_b) {
    int64_t slot = now / SPEED_BUCKET_MS;
    int i = (int)(slot % SPEED_BUCKETS);
    if (w->slot[i] != slot) {
        w->slot[i] = slot;
        w->dist[i] = 0.0f;
        w->out_a[i] = 0.0f;
        w->out_b[i] = 0.0f;
    }
    w->dist[i] += dist;
    w->out_a[i] += out_a;
    w->out_b[i] += out_b;
}

/* Per-second rates over the window; returns the speed (dist/s). */
static float speed_window_rate(const struct speed_window *w, int64_t now, float *rate_a,
                               float *rate_b) {
    int64_t slot = now / SPEED_BUCKET_MS;
    float d = 0.0f, a = 0.0f, b = 0.0f;
    for (int i = 0; i < SPEED_BUCKETS; i++) {
        if (w->slot[i] > slot - SPEED_BUCKETS && w->slot[i] <= slot) {
            d += w->dist[i];
            a += w->out_a[i];
            b += w->out_b[i];
        }
    }
    const float per_s = 1000.0f / (float)SPEED_WINDOW_MS;
    if (rate_a) {
        *rate_a = a * per_s;
    }
    if (rate_b) {
        *rate_b = b * per_s;
    }
    return d * per_s;
}

struct accel_data {
    struct accel_params params;
    float factor;       /* factor applied to the current report */
    float speed;        /* smoothed speed, counts/s */
    float rem_x, rem_y; /* fractional carry */
    int32_t report_dx, report_dy;
    int64_t last_report_ms;
    struct speed_window pointer_window;

    /* Scroll */
    float scroll_factor;
    float scroll_speed; /* smoothed input speed, units/s */
    float rem_w, rem_h;
    int32_t report_dw, report_dh;     /* input of the current report */
    int32_t report_out_w, report_out_h; /* output of the current report */
    int64_t last_scroll_ms;
    struct speed_window scroll_window;
    float vel_w, vel_h;   /* output velocity over the window, units/s */
    float peak_speed;     /* fastest input speed within the peak window */
    float peak_vel_w, peak_vel_h;
    int64_t peak_ms;
    /* Coasting state (system work queue) */
    bool coasting;
    float coast_w, coast_h;
    float coast_rem_w, coast_rem_h;
    int64_t coast_start_ms, coast_last_ms;
    struct k_work_delayable coast_work;
};

static float curve_factor(int32_t min_percent, int32_t max_percent, int32_t speed_low,
                          int32_t speed_high, float speed) {
    float lo = (float)min_percent / 100.0f;
    float hi = (float)max_percent / 100.0f;

    if (speed_high <= speed_low) {
        return speed >= (float)speed_low ? hi : lo;
    }
    if (speed <= (float)speed_low) {
        return lo;
    }
    if (speed >= (float)speed_high) {
        return hi;
    }
    float t = (speed - (float)speed_low) / (float)(speed_high - speed_low);
    t = t * t * (3.0f - 2.0f * t);
    return lo + (hi - lo) * t;
}

static float accel_factor(const struct accel_params *p, float speed) {
    return curve_factor(p->min_percent, p->max_percent, p->speed_low, p->speed_high, speed);
}

static float scroll_factor(const struct accel_params *p, float speed) {
    if (!p->scroll_enabled) {
        return 1.0f;
    }
    return curve_factor(p->scroll_min_percent, p->scroll_max_percent, p->scroll_speed_low,
                        p->scroll_speed_high, speed);
}

/* Only one instance can coast (the HID report is global anyway). */
static struct accel_data *coast_owner;

static void scroll_stop_coasting(struct accel_data *data) {
    data->coasting = false;
    k_work_cancel_delayable(&data->coast_work);
}

static void scroll_emit(int16_t h, int16_t w) {
    zmk_hid_mouse_scroll_set(h, w);
    zmk_endpoint_send_mouse_report();
    zmk_hid_mouse_scroll_set(0, 0);
}

static void scroll_coast_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct accel_data *data = CONTAINER_OF(dwork, struct accel_data, coast_work);
    int64_t now = k_uptime_get();

    if (!data->coasting) {
        /* Release check: the ball stopped. Coast if it was a fast flick. */
        if (now - data->last_scroll_ms < SCROLL_RELEASE_MS) {
            k_work_reschedule(&data->coast_work,
                              K_MSEC(SCROLL_RELEASE_MS - (now - data->last_scroll_ms)));
            return;
        }
        if (data->params.scroll_inertia <= 0 ||
            now - data->peak_ms > SCROLL_PEAK_WINDOW_MS + SCROLL_RELEASE_MS ||
            data->peak_speed < (float)data->params.scroll_inertia_speed) {
            return;
        }
        data->coasting = true;
        data->coast_w = data->peak_vel_w;
        data->coast_h = data->peak_vel_h;
        data->coast_rem_w = data->coast_rem_h = 0.0f;
        data->coast_start_ms = data->coast_last_ms = now;
        coast_owner = data;
        k_work_reschedule(&data->coast_work, K_MSEC(SCROLL_COAST_TICK_MS));
        return;
    }

    int64_t dt_ms = now - data->coast_last_ms;
    if (dt_ms < 1) {
        dt_ms = 1;
    }
    data->coast_last_ms = now;
    float keep = powf((float)data->params.scroll_inertia / 100.0f, (float)dt_ms / 100.0f);
    data->coast_w *= keep;
    data->coast_h *= keep;

    float sw = data->coast_w * (float)dt_ms / 1000.0f + data->coast_rem_w;
    float sh = data->coast_h * (float)dt_ms / 1000.0f + data->coast_rem_h;
    int32_t ow = (int32_t)sw;
    int32_t oh = (int32_t)sh;
    data->coast_rem_w = sw - (float)ow;
    data->coast_rem_h = sh - (float)oh;
    if (ow != 0 || oh != 0) {
        scroll_emit((int16_t)CLAMP(oh, INT16_MIN, INT16_MAX),
                    (int16_t)CLAMP(ow, INT16_MIN, INT16_MAX));
    }

    if (sqrtf(data->coast_w * data->coast_w + data->coast_h * data->coast_h) <
            SCROLL_COAST_STOP_SPEED ||
        now - data->coast_start_ms > SCROLL_COAST_MAX_MS) {
        data->coasting = false;
        return;
    }
    k_work_reschedule(&data->coast_work, K_MSEC(SCROLL_COAST_TICK_MS));
}

/* Any key press stops coasting (releasing a key, e.g. the scroll-layer key, does not). */
static int scroll_coast_key_listener(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);
    if (ev && ev->state && coast_owner && coast_owner->coasting) {
        scroll_stop_coasting(coast_owner);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pointer_accel_scroll_coast, scroll_coast_key_listener);
ZMK_SUBSCRIPTION(pointer_accel_scroll_coast, zmk_position_state_changed);

static int scroll_handle_event(struct accel_data *data, struct input_event *event) {
    int64_t now = k_uptime_get();

    /* The ball moved again: stop coasting and track it normally. */
    if (data->coasting) {
        scroll_stop_coasting(data);
    }

    if (now - data->last_scroll_ms > ACCEL_IDLE_RESET_MS) {
        data->scroll_speed = 0.0f;
        data->scroll_factor = scroll_factor(&data->params, 0.0f);
        data->rem_w = data->rem_h = 0.0f;
        data->report_dw = data->report_dh = 0;
        data->report_out_w = data->report_out_h = 0;
        data->vel_w = data->vel_h = 0.0f;
        data->peak_speed = 0.0f;
        speed_window_reset(&data->scroll_window);
        data->last_scroll_ms = now;
    }

    bool vertical = event->code == INPUT_REL_WHEEL;
    float *rem = vertical ? &data->rem_w : &data->rem_h;
    int32_t in = event->value;
    float scaled = (float)in * data->scroll_factor + *rem;
    int32_t out = (int32_t)scaled;
    *rem = scaled - (float)out;
    out = CLAMP(out, INT16_MIN, INT16_MAX);
    event->value = out;
    if (vertical) {
        data->report_dw += in;
        data->report_out_w += out;
    } else {
        data->report_dh += in;
        data->report_out_h += out;
    }

    if (event->sync) {
        float dist = sqrtf((float)data->report_dw * (float)data->report_dw +
                           (float)data->report_dh * (float)data->report_dh);
        speed_window_add(&data->scroll_window, now, dist, (float)data->report_out_w,
                         (float)data->report_out_h);
        data->scroll_speed =
            speed_window_rate(&data->scroll_window, now, &data->vel_w, &data->vel_h);
        data->scroll_factor = scroll_factor(&data->params, data->scroll_speed);
        if (data->scroll_speed >= data->peak_speed || now - data->peak_ms > SCROLL_PEAK_WINDOW_MS) {
            data->peak_speed = data->scroll_speed;
            data->peak_vel_w = data->vel_w;
            data->peak_vel_h = data->vel_h;
            data->peak_ms = now;
        }
        data->report_dw = data->report_dh = 0;
        data->report_out_w = data->report_out_h = 0;
        data->last_scroll_ms = now;
        if (data->params.scroll_inertia > 0) {
            k_work_reschedule(&data->coast_work, K_MSEC(SCROLL_RELEASE_MS));
        }
    }
    return ZMK_INPUT_PROC_CONTINUE;
}

#if IS_ENABLED(CONFIG_ZMK_POINTER_ACCEL_SETTINGS)
static void accel_load_settings(struct accel_data *data);
#endif

static int accel_handle_event(const struct device *dev, struct input_event *event,
                              uint32_t param1, uint32_t param2,
                              struct zmk_input_processor_state *state) {
    struct accel_data *data = dev->data;

    if (event->type == INPUT_EV_REL &&
        (event->code == INPUT_REL_WHEEL || event->code == INPUT_REL_HWHEEL)) {
        return scroll_handle_event(data, event);
    }
    if (event->type != INPUT_EV_REL ||
        (event->code != INPUT_REL_X && event->code != INPUT_REL_Y)) {
        return ZMK_INPUT_PROC_CONTINUE;
    }
    /* Moving the pointer stops scroll coasting. */
    if (data->coasting) {
        scroll_stop_coasting(data);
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
        speed_window_reset(&data->pointer_window);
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
        float dist = sqrtf((float)data->report_dx * (float)data->report_dx +
                           (float)data->report_dy * (float)data->report_dy);
        speed_window_add(&data->pointer_window, now, dist, 0.0f, 0.0f);
        data->speed = speed_window_rate(&data->pointer_window, now, NULL, NULL);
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
    data->scroll_factor = scroll_factor(&data->params, 0.0f);
    k_work_init_delayable(&data->coast_work, scroll_coast_work_cb);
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
ZMK_CUSTOM_SETTING_DEFINE(accel_setting_scroll_enabled, ACCEL_SUBSYSTEM_ID, "scroll_enabled",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_BOOL,
                          ZMK_CUSTOM_SETTING_VALUE_BOOL(!DT_PROP(ACCEL_INST, scroll_start_disabled)),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE, ZMK_CUSTOM_SETTING_NO_CONSTRAINT);
ACCEL_DEFINE_INT(scroll_min_percent, DT_PROP(ACCEL_INST, scroll_min_percent), 10, 1000);
ACCEL_DEFINE_INT(scroll_max_percent, DT_PROP(ACCEL_INST, scroll_max_percent), 10, 2000);
ACCEL_DEFINE_INT(scroll_speed_low, DT_PROP(ACCEL_INST, scroll_speed_low), 0, 100000);
ACCEL_DEFINE_INT(scroll_speed_high, DT_PROP(ACCEL_INST, scroll_speed_high), 0, 100000);
ACCEL_DEFINE_INT(scroll_inertia, DT_PROP(ACCEL_INST, scroll_inertia), 0, 95);
ACCEL_DEFINE_INT(scroll_inertia_speed, DT_PROP(ACCEL_INST, scroll_inertia_speed), 0, 100000);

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
    if (zmk_custom_setting_get_bool(&accel_setting_scroll_enabled, &enabled) == 0) {
        p.scroll_enabled = enabled;
    }
    accel_read_int(&accel_setting_scroll_min_percent, &p.scroll_min_percent);
    accel_read_int(&accel_setting_scroll_max_percent, &p.scroll_max_percent);
    accel_read_int(&accel_setting_scroll_speed_low, &p.scroll_speed_low);
    accel_read_int(&accel_setting_scroll_speed_high, &p.scroll_speed_high);
    accel_read_int(&accel_setting_scroll_inertia, &p.scroll_inertia);
    accel_read_int(&accel_setting_scroll_inertia_speed, &p.scroll_inertia_speed);

    data->params = p;
    data->factor = accel_factor(&p, data->speed);
    data->scroll_factor = scroll_factor(&p, data->scroll_speed);
    LOG_INF("pointer accel: enabled=%d %d%%..%d%% at %d..%d counts/s", p.enabled,
            p.min_percent, p.max_percent, p.speed_low, p.speed_high);
    LOG_INF("scroll accel: enabled=%d %d%%..%d%% at %d..%d units/s, inertia %d%% from %d",
            p.scroll_enabled, p.scroll_min_percent, p.scroll_max_percent, p.scroll_speed_low,
            p.scroll_speed_high, p.scroll_inertia, p.scroll_inertia_speed);
}

static int accel_settings_listener(const zmk_event_t *eh) {
    if (!accel_instance_data) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    const struct zmk_custom_setting_changed *ev = as_zmk_custom_setting_changed(eh);
    if (ev && ev->setting && ev->setting->custom_subsystem_id != NULL &&
        strcmp(ev->setting->custom_subsystem_id, ACCEL_SUBSYSTEM_ID) != 0) {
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
                .scroll_enabled = !DT_INST_PROP(n, scroll_start_disabled),                         \
                .scroll_min_percent = DT_INST_PROP(n, scroll_min_percent),                         \
                .scroll_max_percent = DT_INST_PROP(n, scroll_max_percent),                         \
                .scroll_speed_low = DT_INST_PROP(n, scroll_speed_low),                             \
                .scroll_speed_high = DT_INST_PROP(n, scroll_speed_high),                           \
                .scroll_inertia = DT_INST_PROP(n, scroll_inertia),                                 \
                .scroll_inertia_speed = DT_INST_PROP(n, scroll_inertia_speed),                     \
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
