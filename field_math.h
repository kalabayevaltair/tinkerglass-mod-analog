// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * field_math.h — Field Toolkit signal processing: distance estimation,
 * smoothed RSSI, 5 s sliding peak MAX, left/right antenna direction (A2 vs A3),
 * and parktronic buzzer timing. Header-only for direct host unit testing.
 */
#ifndef ANALOG_FIELD_MATH_H
#define ANALOG_FIELD_MATH_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

enum {
    FIELD_ENV_OPEN = 0,       /* Open field: path-loss exponent n = 2.0 */
    FIELD_ENV_OBSTACLES = 1,  /* Trees / buildings: path-loss exponent n = 2.8 */
};

static inline double field_env_exponent(int env)
{
    return env == FIELD_ENV_OBSTACLES ? 2.8 : 2.0;
}

/* Log-distance path-loss model: d = 10 ^ ((rssi_1m - rssi_now) / (10 * n)). */
static inline double field_distance_m(double rssi_now, double rssi_1m, int env)
{
    const double n = field_env_exponent(env);
    double exp_v = (rssi_1m - rssi_now) / (10.0 * n);
    if (exp_v < -1.0) exp_v = -1.0;
    if (exp_v > 4.0) exp_v = 4.0;
    double d = pow(10.0, exp_v);
    if (d < 0.1) d = 0.1;
    if (d > 9999.0) d = 9999.0;
    return d;
}

static inline void field_format_dist(double meters, int valid, char *out, size_t cap)
{
    if (!cap) return;
    if (!valid || !isfinite(meters) || meters <= 0.0) {
        snprintf(out, cap, "-- m");
        return;
    }
    if (meters < 1.0) {
        snprintf(out, cap, "~<1 m");
    } else if (meters < 999.5) {
        snprintf(out, cap, "~%d m", (int)lrint(meters));
    } else {
        snprintf(out, cap, "~999+ m");
    }
}

/* ---- Exponential moving average smoother (time-constant tau_ms, ~300-500 ms) ---- */
typedef struct {
    float val;
    int64_t last_ms;
    int init;
} field_ema_t;

static inline float field_ema_update(field_ema_t *e, float sample, int64_t now_ms, float tau_ms)
{
    if (!e->init) {
        e->val = sample;
        e->last_ms = now_ms;
        e->init = 1;
        return e->val;
    }
    int64_t dt = now_ms - e->last_ms;
    e->last_ms = now_ms;
    if (dt <= 0) return e->val;
    if (dt > 5000 || tau_ms <= 1.0f) {
        e->val = sample;
        return e->val;
    }
    float alpha = 1.0f - expf(-(float)dt / tau_ms);
    e->val += alpha * (sample - e->val);
    return e->val;
}

/* ---- Sliding window peak MAX (default 5000 ms) ---- */
#define FIELD_PEAK_CAP 128

typedef struct {
    int64_t ts[FIELD_PEAK_CAP];
    float db[FIELD_PEAK_CAP];
    int head;
    int count;
} field_peak_t;

static inline float field_peak_push(field_peak_t *p, int64_t now_ms, float db, int64_t window_ms)
{
    p->ts[p->head] = now_ms;
    p->db[p->head] = db;
    p->head = (p->head + 1) % FIELD_PEAK_CAP;
    if (p->count < FIELD_PEAK_CAP) p->count++;

    float best = db;
    for (int i = 0; i < p->count; i++) {
        int idx = (p->head - 1 - i + FIELD_PEAK_CAP) % FIELD_PEAK_CAP;
        if (now_ms - p->ts[idx] <= window_ms) {
            if (p->db[idx] > best) best = p->db[idx];
        }
    }
    return best;
}

/* ---- Directional L/R indicator from A2 (left, bit 2) vs A3 (right, bit 3) ---- */
enum {
    FIELD_DIR_LEFT = -1,
    FIELD_DIR_CENTER = 0,
    FIELD_DIR_RIGHT = 1,
};

typedef struct {
    field_ema_t diff_ema;
    int dir;                 /* FIELD_DIR_* */
} field_dir_t;

/* Update with A2 (left) and A3 (right) dB; returns FIELD_DIR_LEFT (-1), CENTER (0), RIGHT (+1). */
static inline int field_dir_update(field_dir_t *d, float left_db, float right_db, int four_ok, int64_t now_ms)
{
    if (!four_ok) {
        d->dir = FIELD_DIR_CENTER;
        d->diff_ema.init = 0;
        return d->dir;
    }
    /* positive = left antenna (A2) stronger than right antenna (A3) */
    float diff = field_ema_update(&d->diff_ema, left_db - right_db, now_ms, 350.0f);
    const float enter_db = 2.0f;
    const float exit_db = 0.8f;
    if (d->dir == FIELD_DIR_LEFT) {
        if (diff <= -enter_db) d->dir = FIELD_DIR_RIGHT;
        else if (diff < exit_db) d->dir = FIELD_DIR_CENTER;
    } else if (d->dir == FIELD_DIR_RIGHT) {
        if (diff >= enter_db) d->dir = FIELD_DIR_LEFT;
        else if (diff > -exit_db) d->dir = FIELD_DIR_CENTER;
    } else {
        if (diff >= enter_db) d->dir = FIELD_DIR_LEFT;
        else if (diff <= -enter_db) d->dir = FIELD_DIR_RIGHT;
    }
    return d->dir;
}

/* ---- Acoustic parktronic: interval (ms) & tone frequency (Hz) from smoothed RSSI ---- */
static inline int field_parktronic_interval_ms(float rssi_db)
{
    /* Map -88 dB (weakest) .. -25 dB (strongest) -> 1000 ms .. 85 ms */
    float t = (rssi_db - (-88.0f)) / 63.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    float curve = powf(1.0f - t, 1.5f);
    return (int)lrintf(85.0f + curve * 915.0f);
}

static inline int field_parktronic_hz(float rssi_db)
{
    /* Stay inside DJI Goggles 3 piezo sweet spot (2.2 - 3.4 kHz, resonance ~2.73 kHz) */
    float t = (rssi_db - (-88.0f)) / 63.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return (int)lrintf(2200.0f + t * 1200.0f);
}

/* ---- VTX power calibration presets (1 m reference slots) ---- */
enum {
    FIELD_VTX_STD = 0,     /* Standard single rssi_1m (default) */
    FIELD_VTX_25MW = 1,    /* 25 mW preset slot (rssi_1m_25mw) */
    FIELD_VTX_100MW = 2,   /* 100 mW+ preset slot (rssi_1m_100mw) */
    FIELD_VTX_CUSTOM = 3,  /* Custom slot (rssi_1m) */
};

static inline int field_effective_rssi_1m(int preset, int rssi_1m, int rssi_1m_25mw, int rssi_1m_100mw)
{
    if (preset == FIELD_VTX_25MW) return rssi_1m_25mw;
    if (preset == FIELD_VTX_100MW) return rssi_1m_100mw;
    return rssi_1m;
}

static inline const char *field_vtx_preset_name(int preset)
{
    switch (preset) {
    case FIELD_VTX_25MW:   return "25 mW";
    case FIELD_VTX_100MW:  return "100 mW+";
    case FIELD_VTX_CUSTOM: return "Custom";
    default:               return "Standard";
    }
}

static inline const char *field_vtx_preset_key(int preset)
{
    if (preset == FIELD_VTX_25MW) return "rssi_1m_25mw";
    if (preset == FIELD_VTX_100MW) return "rssi_1m_100mw";
    return "rssi_1m";
}

/* ---- RSSI Low Alert with EMA smoothing, debounce, hysteresis & cooldown ---- */
#define FIELD_ALERT_HOLD_MS     600
#define FIELD_ALERT_COOLDOWN_MS 4000

typedef struct {
    field_ema_t ema;
    int64_t below_since_ms;
    int64_t last_beep_ms;
} field_rssi_alert_t;

static inline void field_rssi_alert_reset(field_rssi_alert_t *a)
{
    a->ema.init = 0;
    a->below_since_ms = 0;
}

/* Returns 1 when a low-RSSI warning beep should be emitted, 0 otherwise. */
static inline int field_rssi_alert_tick(field_rssi_alert_t *a, float signal_db, int video_ok,
                                        int threshold_db, int64_t now_ms, int64_t cooldown_ms)
{
    if (threshold_db >= 0 || !video_ok) {
        field_rssi_alert_reset(a);
        return 0;
    }
    if (cooldown_ms < 500) cooldown_ms = FIELD_ALERT_COOLDOWN_MS;
    float smooth = field_ema_update(&a->ema, signal_db, now_ms, 500.0f);
    if (smooth < (float)threshold_db) {
        if (a->below_since_ms <= 0) a->below_since_ms = now_ms;
        if (now_ms - a->below_since_ms >= FIELD_ALERT_HOLD_MS &&
            (a->last_beep_ms <= 0 || now_ms - a->last_beep_ms >= cooldown_ms)) {
            a->last_beep_ms = now_ms;
            return 1;
        }
    } else if (smooth >= (float)threshold_db + 1.5f) {
        a->below_since_ms = 0;
    }
    return 0;
}

/* ---- 30-second RSSI history sparkline ring buffer (1 Hz bins) ---- */
#define FIELD_HIST_LEN  30
#define FIELD_HIST_NONE ((int8_t)-127)

typedef struct {
    int8_t samples[FIELD_HIST_LEN];
    int head;
    int count;
    int64_t bucket_ms;
    int acc_sum;
    int acc_n;
} field_rssi_hist_t;

static inline void field_rssi_hist_init(field_rssi_hist_t *h)
{
    for (int i = 0; i < FIELD_HIST_LEN; i++) h->samples[i] = FIELD_HIST_NONE;
    h->head = 0;
    h->count = 0;
    h->bucket_ms = 0;
    h->acc_sum = 0;
    h->acc_n = 0;
}

/* Feed samples (e.g. at 5 Hz); commits a 1 s average into the 30 s ring. Returns 1 on new bin. */
static inline int field_rssi_hist_push(field_rssi_hist_t *h, int signal_db, int video_ok, int64_t now_ms)
{
    if (video_ok) {
        int clamped = signal_db < -100 ? -100 : signal_db > -20 ? -20 : signal_db;
        h->acc_sum += clamped;
        h->acc_n++;
    }
    if (h->bucket_ms <= 0) {
        h->bucket_ms = now_ms;
        return 0;
    }
    if (now_ms - h->bucket_ms < 1000) return 0;
    int8_t v = h->acc_n > 0 ? (int8_t)(h->acc_sum / h->acc_n) : FIELD_HIST_NONE;
    h->samples[h->head] = v;
    h->head = (h->head + 1) % FIELD_HIST_LEN;
    if (h->count < FIELD_HIST_LEN) h->count++;
    h->bucket_ms = now_ms;
    h->acc_sum = 0;
    h->acc_n = 0;
    return 1;
}

/* Copy 30 bins oldest -> newest into out[], left-padded with FIELD_HIST_NONE. */
static inline void field_rssi_hist_copy(const field_rssi_hist_t *h, int8_t out[FIELD_HIST_LEN])
{
    const int pad = FIELD_HIST_LEN - h->count;
    for (int i = 0; i < pad; i++) out[i] = FIELD_HIST_NONE;
    const int oldest = (h->head - h->count + FIELD_HIST_LEN) % FIELD_HIST_LEN;
    for (int i = 0; i < h->count; i++)
        out[pad + i] = h->samples[(oldest + i) % FIELD_HIST_LEN];
}

#endif /* ANALOG_FIELD_MATH_H */
