#include "drift_src.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* 16-tap Blackman-Harris windowed sinc interpolator.  The table includes
 * one extra phase (SUBPH) at exactly t=1.0 so adjacent phases can be
 * linearly interpolated; this keeps fractional-delay error far below the
 * test SNR gates while still being cheap in the audio callback. */
static double coeff[DRIFT_SRC_SUBPH + 1][DRIFT_SRC_TAPS];
static int    coeff_ready = 0;

static double sinc_pi(double x)
{
    if (fabs(x) < 1e-12) return 1.0;
    double px = 3.14159265358979323846 * x;
    return sin(px) / px;
}

static double bh_window(double z)
{
    /* z = d / (TAPS/2), |z| <= 1.  Blackman-Harris (4-term). */
    const double pi = 3.14159265358979323846;
    return 0.35875 + 0.48829 * cos(pi * z) + 0.14128 * cos(2.0 * pi * z) +
           0.01168 * cos(3.0 * pi * z);
}

static void ensure_coeff(void)
{
    if (coeff_ready) return;
    const int    left = DRIFT_SRC_TAPS / 2 - 1;
    const double half = (double)(DRIFT_SRC_TAPS / 2);
    for (int s = 0; s <= DRIFT_SRC_SUBPH; s++) {
        double t   = (double)s / (double)DRIFT_SRC_SUBPH;
        double sum = 0.0;
        for (int k = 0; k < DRIFT_SRC_TAPS; k++) {
            double offset = (double)(k - left);
            double d      = t - offset;
            double w      = 0.0;
            if (fabs(d) < half) {
                w = sinc_pi(d) * bh_window(d / half);
            }
            coeff[s][k] = w;
            sum += w;
        }
        if (fabs(sum) > 1e-12) {
            for (int k = 0; k < DRIFT_SRC_TAPS; k++) coeff[s][k] /= sum;
        } else {
            coeff[s][left] = 1.0;
        }
    }
    coeff_ready = 1;
}

static size_t next_pow2(size_t n)
{
    size_t p = 1;
    while (p < n) p <<= 1;
    return p;
}

void drift_src_init_capacity(DriftSrc *s, int channels, size_t min_frames)
{
    ensure_coeff();
    if (min_frames < (size_t)DRIFT_SRC_FIFO) min_frames = (size_t)DRIFT_SRC_FIFO;
    size_t cap = next_pow2(min_frames);
    memset(s, 0, sizeof(*s));
    s->buf       = (int32_t *)calloc((cap + DRIFT_SRC_TAPS) * (size_t)(channels > 0 ? channels : 1), sizeof(int32_t));
    s->mask      = cap - 1;
    s->channels  = channels;
    s->ratio     = 1.0;
    s->write_idx = 0;
    s->read_idx  = 0;
    s->read_frac = 0.0;
    s->avail     = 0;
}

void drift_src_init(DriftSrc *s, int channels)
{
    drift_src_init_capacity(s, channels, (size_t)DRIFT_SRC_FIFO);
}

void drift_src_destroy(DriftSrc *s)
{
    free(s->buf);
    s->buf = NULL;
}

void drift_src_reset(DriftSrc *s)
{
    s->write_idx = 0;
    s->read_idx  = 0;
    s->read_frac = 0.0;
    s->avail     = 0;
}

void drift_src_set_ratio(DriftSrc *s, double ratio)
{
    if (!(ratio > 0.0)) ratio = 1.0;
    s->ratio = ratio;
}

void drift_src_push(DriftSrc *s, const int32_t *interleaved, size_t frames)
{
    if (!s || !s->buf || !interleaved || frames == 0) return;
    int      ch  = s->channels;
    if (ch <= 0) return;
    size_t   cap = s->mask + 1;
    size_t   w   = s->write_idx;

    /* Never overwrite unread frames. */
    size_t space = (s->avail < cap) ? (cap - s->avail) : 0;
    if (frames > space) frames = space;
    if (frames == 0) return;

    size_t first = cap - w;
    if (first > frames) first = frames;
    memcpy(s->buf + w * (size_t)ch, interleaved, first * (size_t)ch * sizeof(int32_t));
    if (first < frames) {
        memcpy(s->buf, interleaved + first * (size_t)ch,
               (frames - first) * (size_t)ch * sizeof(int32_t));
    }
    if (w < DRIFT_SRC_TAPS || first < frames) {
        /* Keep the mirror of the first frames behind the ring's end. */
        memcpy(s->buf + cap * (size_t)ch, s->buf, DRIFT_SRC_TAPS * (size_t)ch * sizeof(int32_t));
    }
    s->write_idx = (w + frames) & s->mask;
    s->avail    += frames;
}

size_t drift_src_avail(const DriftSrc *s)
{
    return s ? s->avail : 0;
}

size_t drift_src_input_needed(const DriftSrc *s, size_t out_frames)
{
    if (!s || out_frames == 0) return 0;
    double step = (s->ratio > 0.0) ? (1.0 / s->ratio) : 1.0;
    /* The symmetric 16-tap kernel looks ahead TAPS/2 frames beyond the
     * integer source position of the last output sample.  Reserving all 16
     * taps as future lookahead wasted most of a one-packet jitter cushion. */
    double last = s->read_frac + (double)(out_frames - 1u) * step;
    size_t n = (size_t)floor(last) + (size_t)(DRIFT_SRC_TAPS / 2) + 1u;
    return n;
}

static inline int32_t clamp32(double v)
{
    if (v >  2147483647.0) return  2147483647;
    if (v < -2147483648.0) return -2147483647 - 1;
    return (int32_t)v;
}

static size_t process_passthrough(DriftSrc *s,
                                  int32_t * const *planar_out, size_t out_frames,
                                  size_t *produced)
{
    int    ch = s->channels;
    size_t n  = out_frames;
    if (n > s->avail) n = s->avail;
    size_t cap = s->mask + 1;
    size_t ridx = s->read_idx;

    for (size_t k = 0; k < n; k++) {
        size_t ri = (ridx + k) & s->mask;
        for (int c = 0; c < ch; c++) {
            planar_out[c][k] = s->buf[ri * (size_t)ch + c];
        }
    }
    for (int c = 0; c < ch; c++) {
        if (n < out_frames) {
            memset(planar_out[c] + n, 0, (out_frames - n) * sizeof(int32_t));
        }
    }
    (void)cap;
    s->read_idx  = (ridx + n) & s->mask;
    s->avail    -= n;
    s->read_frac = 0.0;
    if (produced) *produced = n;
    return n;
}

size_t drift_src_process(DriftSrc *s,
                         int32_t * const *planar_out, size_t out_frames,
                         size_t *produced)
{
    int    ch = s->channels;
    double step = 1.0 / s->ratio;

    if (produced) *produced = 0;
    if (ch <= 0 || !s->buf) return 0;

    /* Bit-exact passthrough at unity ratio with integer phase.  This makes
     * the 0 ppm drift-comp path transparent (bit-exact for 24/32-bit). */
    if (s->ratio == 1.0 && s->read_frac == 0.0) {
        return process_passthrough(s, planar_out, out_frames, produced);
    }

    /* Count output samples whose current (floor) source frame exists.  Near
     * the end of the available block the loop below extrapolates any missing
     * future taps, so a single jitter-buffer packet is still sufficient at
     * packet-arrival boundaries.  When a full output block is buffered, also
     * allow the final fractional output position to reference the next
     * (virtual) source frame: at ratio < 1 the last output can land just past
     * the retained block even though the cushion itself is intact. */
    double limit = (double)s->avail - s->read_frac;
    if (s->avail >= out_frames) limit = (double)s->avail + 1.0 - s->read_frac;
    double max_out_d = 0.0;
    if (limit > 0.0) {
        double cnt = floor(limit / step - 1e-12);
        if (cnt < 0.0) cnt = 0.0;
        max_out_d = cnt + 1.0;
    }
    size_t max_out = (max_out_d >= (double)out_frames)
                         ? out_frames
                         : (size_t)max_out_d;

    if (max_out < out_frames) {
        for (int c = 0; c < ch; c++) {
            memset(planar_out[c] + max_out, 0,
                   (out_frames - max_out) * sizeof(int32_t));
        }
    }
    if (produced) *produced = max_out;
    if (max_out == 0) return 0;

    size_t stride   = (size_t)ch;
    int    leftmost = DRIFT_SRC_TAPS / 2 - 1;

    for (size_t k = 0; k < max_out; k++) {
        double pos  = s->read_frac + (double)k * step;
        size_t ridx = (size_t)pos;
        double t    = pos - (double)ridx;
        double sp   = t * (double)DRIFT_SRC_SUBPH;
        int    s0   = (int)sp;
        if (s0 < 0) s0 = 0;
        if (s0 >= DRIFT_SRC_SUBPH) s0 = DRIFT_SRC_SUBPH - 1;
        int    s1   = s0 + 1;
        double f    = sp - (double)s0;
        if (f < 0.0) f = 0.0;
        if (f > 1.0) f = 1.0;

        int si0 = (int)ridx - leftmost;
        int right_avail = (int)s->avail - 1 - (int)ridx;

        /* Interpolated kernel for this phase, shared by all channels. */
        double w[DRIFT_SRC_TAPS];
        for (int tap = 0; tap < DRIFT_SRC_TAPS; tap++) {
            w[tap] = coeff[s0][tap] + (coeff[s1][tap] - coeff[s0][tap]) * f;
        }

        if (right_avail >= leftmost + 1) {
            /* Whole kernel is buffered.  The mirrored tail keeps the window
             * contiguous, so channels can be filtered pairwise without
             * per-tap wrap checks. */
            size_t         start = (s->read_idx + ridx - (size_t)leftmost) & s->mask;
            const int32_t *x     = s->buf + start * stride;
            int            c     = 0;
            for (; c + 1 < ch; c += 2) {
                double a = 0.0, b = 0.0;
                for (int tap = 0; tap < DRIFT_SRC_TAPS; tap++) {
                    a += w[tap] * (double)x[(size_t)tap * stride + (size_t)c];
                    b += w[tap] * (double)x[(size_t)tap * stride + (size_t)c + 1u];
                }
                planar_out[c][k]     = clamp32(a);
                planar_out[c + 1][k] = clamp32(b);
            }
            if (c < ch) {
                double a = 0.0;
                for (int tap = 0; tap < DRIFT_SRC_TAPS; tap++) {
                    a += w[tap] * (double)x[(size_t)tap * stride + (size_t)c];
                }
                planar_out[c][k] = clamp32(a);
            }
            continue;
        }

        /* Near the end of a buffered block (one-packet jitter cushion at a
         * packet-arrival boundary), extrapolate the missing lookahead taps
         * from recent samples with a short polynomial predictor and keep the
         * same 16-tap kernel.  This stays zero-latency and avoids a kernel
         * discontinuity at the boundary. */
        const int K = 6;
        int nk = (int)s->avail < K ? (int)s->avail : K;
        for (int c = 0; c < ch; c++) {
            double delta[6];
            double v[6];
            for (int j = 0; j < nk; j++) {
                size_t pos = (s->read_idx + s->avail - 1 - (size_t)j) & s->mask;
                v[j] = (double)s->buf[pos * stride + (size_t)c];
            }
            for (int j = nk; j < K; j++) v[j] = v[nk - 1];
            for (int order = 0; order < K; order++) {
                delta[order] = v[0];
                for (int j = 0; j < K - 1 - order; j++) v[j] = v[j] - v[j + 1];
            }
            double pred[DRIFT_SRC_TAPS / 2 + 3];
            for (int d = 1; d <= leftmost + 2; d++) {
                double val = 0.0;
                double binom = 1.0; /* C(d+j-1, j) */
                for (int j = 0; j < K; j++) {
                    if (j > 0) binom *= (double)(d + j - 1) / (double)j;
                    val += binom * delta[j];
                }
                pred[d] = val;
            }
            double acc = 0.0;
            for (int tap = 0; tap < DRIFT_SRC_TAPS; tap++) {
                int    si = si0 + tap;
                double sv;
                if (si < 0) {
                    size_t rb_pos = (s->read_idx - (size_t)(-si)) & s->mask;
                    sv = (double)s->buf[rb_pos * stride + (size_t)c];
                } else if ((size_t)si >= s->avail) {
                    int d = si - ((int)s->avail - 1);
                    if (d <= leftmost + 2) sv = pred[d];
                    else sv = pred[leftmost + 2];
                } else {
                    size_t rb_pos = (s->read_idx + (size_t)si) & s->mask;
                    sv = (double)s->buf[rb_pos * stride + (size_t)c];
                }
                acc += w[tap] * sv;
            }
            planar_out[c][k] = clamp32(acc);
        }
    }

    double advance  = s->read_frac + (double)max_out * step;
    size_t consumed = (size_t)advance;
    if (consumed > s->avail) consumed = s->avail;
    s->read_frac    = advance - (double)consumed;
    s->read_idx     = (s->read_idx + consumed) & s->mask;
    s->avail       -= consumed;

    return consumed;
}
