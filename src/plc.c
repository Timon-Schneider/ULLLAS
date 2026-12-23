#include "plc.h"

#include <math.h>
#include <string.h>

/* Up to HOLD_MS a continuation still sounds like the original; then it fades out
 * within FADE_MS. */
#define HOLD_MS  10
#define FADE_MS  10
#define BLEND_MS 2
/* Without enough history, the last sample is held and faded out. */
#define HELD_FADE_MS 5

/* What the repeated passage has to resemble: the last MATCH frames.  Lags are
 * searched in steps of COARSE frames first. */
#define MATCH   384
#define COARSE  4
#define MIN_LAG 128
#define MAX_LAG 3500 /* 73 ms at 48 kHz */

void plc_init(PlcState *s, int channels, unsigned int sample_rate, int enabled) {
    memset(s, 0, sizeof(*s));
    s->channels    = channels < PLC_CHANNELS ? channels : PLC_CHANNELS;
    s->enabled     = enabled;
    s->sample_rate = sample_rate > 0 ? sample_rate : 48000;
    s->blend       = s->sample_rate * BLEND_MS / 1000u;
}

void plc_reset(PlcState *s) {
    s->history_count = 0;
    s->active        = 0;
}

static void remember(PlcState *s, const int32_t *frame) {
    memcpy(s->history + (size_t)s->history_pos * (size_t)s->channels, frame, (size_t)s->channels * sizeof(int32_t));
    s->history_pos = (s->history_pos + 1) % PLC_HISTORY;
    if (s->history_count < PLC_HISTORY) s->history_count++;
}

/* Linear prediction by Burg's method: x[t] = a[0]*x[t-1] + a[1]*x[t-2] + ...
 * It gets by with little audio and never yields a growing continuation. */
static void fit_prediction(const double *x, double *a) {
    const int n = MATCH;
    double    f[MATCH], b[MATCH], energy = 0.0;
    for (int t = 0; t < n; t++) {
        f[t] = b[t] = x[t];
        energy += x[t] * x[t];
    }
    memset(a, 0, PLC_ORDER * sizeof(*a));
    for (int m = 0; m < PLC_ORDER; m++) {
        double num = 0.0, den = 0.0;
        for (int t = m + 1; t < n; t++) {
            num += f[t] * b[t - 1];
            den += f[t] * f[t] + b[t - 1] * b[t - 1];
        }
        /* Nothing left to predict but rounding errors. */
        if (den <= 1e-14 * energy) break;
        double k = 2.0 * num / den;
        for (int i = 0; i < m - 1 - i; i++) {
            double lo = a[i], hi = a[m - 1 - i];
            a[i]         = lo - k * hi;
            a[m - 1 - i] = hi - k * lo;
        }
        if (m % 2 == 1) a[m / 2] -= k * a[m / 2];
        a[m] = k;
        for (int t = n - 1; t > m; t--) {
            double ft = f[t];
            f[t]      = ft - k * b[t - 1];
            b[t]      = b[t - 1] - k * ft;
        }
    }
}

/* Sample of the frame `back` frames before the gap (1 = the last one). */
static double past(const PlcState *s, int back, int ch) {
    int at = (s->history_pos - back + PLC_HISTORY) % PLC_HISTORY;
    return (double)s->history[(size_t)at * (size_t)s->channels + (size_t)ch];
}

/* How much the last `match` values of x resemble those `lag` before: -1 to 1. */
static double resemblance(const double *x, int n, int match, int lag) {
    double ab = 0.0, aa = 0.0, bb = 0.0;
    for (int t = n - match; t < n; t++) {
        ab += x[t] * x[t - lag];
        aa += x[t] * x[t];
        bb += x[t - lag] * x[t - lag];
    }
    return aa > 0.0 && bb > 0.0 ? ab / sqrt(aa * bb) : 0.0;
}

static int find_lag(const PlcState *s, int ch, int max_lag) {
    double coarse[(MAX_LAG + MATCH) / COARSE], x[MAX_LAG + MATCH];
    int    n = (max_lag + MATCH) / COARSE * COARSE;
    for (int t = 0; t < n; t++) x[t] = past(s, n - t, ch);
    for (int i = 0; i < n / COARSE; i++) {
        coarse[i] = 0.0;
        for (int k = 0; k < COARSE; k++) coarse[i] += x[i * COARSE + k];
    }
    int    around = MIN_LAG / COARSE, best = MIN_LAG;
    double top = -2.0;
    for (int lag = around; lag <= (n - MATCH) / COARSE; lag++) {
        double r = resemblance(coarse, n / COARSE, MATCH / COARSE, lag);
        if (r > top) {
            top    = r;
            around = lag;
        }
    }
    top = -2.0;
    for (int lag = (around - 1) * COARSE; lag <= (around + 1) * COARSE; lag++) {
        if (lag < MIN_LAG || lag > n - MATCH) continue;
        double r = resemblance(x, n, MATCH, lag);
        if (r > top) {
            top  = r;
            best = lag;
        }
    }
    return best;
}

/* A gap begins. */
static void start(PlcState *s) {
    s->active = 1;
    s->pos = s->blended = 0;
    s->hold             = s->sample_rate * HOLD_MS / 1000u;
    s->fade             = s->sample_rate * FADE_MS / 1000u;
    /* Shorter above 200 kHz, to leave room for the repeated passage. */
    if (s->hold > PLC_HISTORY / 4) s->hold = PLC_HISTORY / 4;
    if (s->fade > PLC_HISTORY / 4) s->fade = PLC_HISTORY / 4;
    memset(s->coeff, 0, sizeof(s->coeff));
    memset(s->recent, 0, sizeof(s->recent));

    /* The passage must not be overwritten while it is in use. */
    int max_lag = PLC_HISTORY - (int)(s->hold + s->fade + s->blend);
    if (max_lag > s->history_count - MATCH) max_lag = s->history_count - MATCH;
    if (max_lag > MAX_LAG) max_lag = MAX_LAG;
    if (max_lag < 2 * MIN_LAG) {
        s->hold   = 0;
        s->fade   = s->sample_rate * HELD_FADE_MS / 1000u;
        s->lag    = 1;
        s->source = (s->history_pos - 1 + PLC_HISTORY) % PLC_HISTORY;
        for (int ch = 0; ch < s->channels; ch++) s->gain[ch] = s->history_count > 0 ? 1.0 : 0.0;
        return;
    }

    /* One lag for all channels keeps the stereo image; the loudest decides. */
    int    loudest = 0;
    double most    = -1.0;
    for (int ch = 0; ch < s->channels; ch++) {
        double energy = 0.0;
        for (int back = 1; back <= MATCH; back++) energy += past(s, back, ch) * past(s, back, ch);
        if (energy > most) {
            most    = energy;
            loudest = ch;
        }
    }
    s->lag    = find_lag(s, loudest, max_lag);
    s->source = (s->history_pos - s->lag + PLC_HISTORY) % PLC_HISTORY;
    for (int ch = 0; ch < s->channels; ch++) {
        double ab = 0.0, bb = 0.0, differ[MATCH];
        for (int back = 1; back <= MATCH; back++) {
            double before = past(s, back + s->lag, ch);
            ab += past(s, back, ch) * before;
            bb += before * before;
        }
        s->gain[ch] = bb > 0.0 ? fmin(fmax(ab / bb, 0.0), 1.0) : 0.0;
        for (int t = 0; t < MATCH; t++) {
            differ[t] = past(s, MATCH - t, ch) - s->gain[ch] * past(s, MATCH - t + s->lag, ch);
        }
        fit_prediction(differ, s->coeff[ch]);
        memcpy(s->recent[ch], differ + MATCH - PLC_ORDER, sizeof(s->recent[ch]));
    }
}

static int faded_out(const PlcState *s) {
    return s->pos >= s->hold + s->fade;
}

/* The next frame of the concealment. */
static void next_frame(PlcState *s, double *frame) {
    if (faded_out(s)) {
        for (int ch = 0; ch < s->channels; ch++) frame[ch] = 0.0;
        return;
    }
    double         gain   = s->pos < s->hold ? 1.0 : 1.0 - (double)(s->pos - s->hold) / (double)s->fade;
    size_t         at     = ((size_t)s->source + s->pos % (unsigned)s->lag) % PLC_HISTORY;
    const int32_t *repeat = s->history + at * (size_t)s->channels;
    for (int ch = 0; ch < s->channels; ch++) {
        double  *recent = s->recent[ch], differ = 0.0;
        unsigned newest = s->pos + PLC_ORDER - 1u;
        for (unsigned i = 0; i < PLC_ORDER; i++) differ += s->coeff[ch][i] * recent[(newest - i) % PLC_ORDER];
        recent[s->pos % PLC_ORDER] = differ;
        frame[ch]                  = gain * (s->gain[ch] * (double)repeat[ch] + differ);
    }
    s->pos++;
}

static int32_t to_sample(double v) {
    if (v >= 2147483647.0) return INT32_MAX;
    if (v <= -2147483648.0) return INT32_MIN;
    return (int32_t)v;
}

void plc_observe_packet(PlcState *s, int32_t *interleaved, int num_frames) {
    if (!s || !s->enabled || !interleaved) return;
    for (int i = 0; i < num_frames; i++) {
        int32_t *frame = interleaved + (size_t)i * (size_t)s->channels;
        if (s->active) {
            double from[PLC_CHANNELS], g = (double)++s->blended / (double)(s->blend + 1u);
            next_frame(s, from);
            for (int ch = 0; ch < s->channels; ch++) {
                frame[ch] = to_sample(from[ch] + g * ((double)frame[ch] - from[ch]));
            }
            if (s->blended >= s->blend) s->active = 0;
        }
        remember(s, frame);
    }
}

void plc_conceal(PlcState *s, size_t frames, int32_t *out) {
    if (!s) return;
    if (!s->enabled) {
        memset(out, 0, frames * (size_t)s->channels * sizeof(int32_t));
        return;
    }
    /* Lost again while still blending: go on from what was played. */
    if (!s->active || s->blended > 0) start(s);
    for (size_t i = 0; i < frames; i++) {
        int32_t *frame = out + i * (size_t)s->channels;
        double   v[PLC_CHANNELS];
        next_frame(s, v);
        for (int ch = 0; ch < s->channels; ch++) frame[ch] = to_sample(v[ch]);
        remember(s, frame);
    }
}

void plc_mute(PlcState *s) {
    if (!s->enabled) return;
    s->active  = 1;
    s->blended = 0;
    s->pos     = s->hold + s->fade;
}
