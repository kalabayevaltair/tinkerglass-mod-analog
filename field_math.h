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

#endif /* ANALOG_FIELD_MATH_H */
