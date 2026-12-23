#include "drift_src.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* An output sample between two input frames is a weighted sum of the last
 * DRIFT_SRC_TAPS frames, up to DRIFT_SRC_LOOKAHEAD of them after its position.
 * More lookahead would eat into the jitter buffer, so the filter is lopsided: it
 * makes up for the missing future with a longer past.  The weights are those with
 * the least mean square error for a signal of a given spectrum.
 *
 * With so little lookahead the error cannot be small everywhere; the spectrum
 * decides where it goes.  A plain windowed sinc is perfect up to 12 kHz and lets
 * the treble pulsate by several dB at the rate at which the two clocks drift. */
typedef struct {
    int    bands;
    double edge[6];  /* upper end of each band; 1 = half the sample rate */
    double level[6]; /* dB */
} Spectrum;

/* Relative to the signal, the error is below -95 dB up to 10 kHz and still below
 * -35 dB (0.1 dB of ripple) at 20 kHz, for a sample rate of 48 kHz.  Lowering the
 * top band improves on that, but amplifies what lies above: with -99 dB by 11 dB
 * instead of 3, which makes clicks worse and wastes headroom. */
static const Spectrum FULL = {6, {0.5, 0.62, 0.75, 0.84, 0.91, 1.0}, {0, -19, -39, -52, -62, -80}};
/* If packets are late, the last frames of a block have to do with less lookahead.
 * Demanding as much treble as above would amplify it instead. */
static const Spectrum SHORT = {4, {0.5, 0.62, 0.75, 1.0}, {0, -19, -39, -50}};
/* With no lookahead at all it is a prediction, and that only works for what music
 * mostly consists of. */
static const Spectrum NONE = {5, {0.1, 0.25, 0.5, 0.75, 1.0}, {0, -8, -18, -34, -44}};

/* Positions between two frames for which weights are stored.  Interpolating
 * between adjacent ones adds an error below -110 dB (full) and -75 dB (late). */
#define LATE_SUBPH 128

typedef double Weights[DRIFT_SRC_TAPS];
static Weights full[DRIFT_SRC_SUBPH + 1];
/* By the number of frames available after the position.  With none, it may be up
 * to two frames past the newest one, see drift_src_process(). */
static Weights late[DRIFT_SRC_LOOKAHEAD][2 * LATE_SUBPH + 1];
static int     weights_ready = 0;

/* Correlation of two samples of such a signal that are x frames apart. */
static double correlation(const Spectrum *sp, double x)
{
    const double pi  = 3.14159265358979323846;
    double       sum = 0.0;
    for (int i = 0; i < sp->bands; i++) {
        double power = pow(10.0, sp->level[i] / 10.0);
        double next  = i + 1 < sp->bands ? pow(10.0, sp->level[i + 1] / 10.0) : 0.0;
        double px    = pi * x * sp->edge[i];
        sum += (power - next) * sp->edge[i] * (fabs(px) < 1e-9 ? 1.0 : sin(px) / px);
    }
    return sum;
}

typedef struct {
    const Spectrum *spectrum;
    double          chol[DRIFT_SRC_TAPS][DRIFT_SRC_TAPS]; /* of the correlation matrix, lower half */
    Weights         flat;                                 /* its inverse times (1, 1, ...) */
    double          flat_sum;
} Design;

static void solve(const Design *d, double *x)
{
    for (int i = 0; i < DRIFT_SRC_TAPS; i++) {
        for (int j = 0; j < i; j++) x[i] -= d->chol[i][j] * x[j];
        x[i] /= d->chol[i][i];
    }
    for (int i = DRIFT_SRC_TAPS - 1; i >= 0; i--) {
        for (int j = i + 1; j < DRIFT_SRC_TAPS; j++) x[i] -= d->chol[j][i] * x[j];
        x[i] /= d->chol[i][i];
    }
}

static void design_init(Design *d, const Spectrum *spectrum)
{
    d->spectrum = spectrum;
    for (int i = 0; i < DRIFT_SRC_TAPS; i++) {
        for (int j = 0; j <= i; j++) {
            double v = correlation(spectrum, (double)(i - j));
            for (int k = 0; k < j; k++) v -= d->chol[i][k] * d->chol[j][k];
            d->chol[i][j] = i == j ? sqrt(v) : v / d->chol[j][j];
        }
    }
    for (int i = 0; i < DRIFT_SRC_TAPS; i++) d->flat[i] = 1.0;
    solve(d, d->flat);
    d->flat_sum = 0.0;
    for (int i = 0; i < DRIFT_SRC_TAPS; i++) d->flat_sum += d->flat[i];
}

/* Weights for the position `pos`, counted from the oldest of the frames used. */
static void design_weights(const Design *d, double pos, double *w)
{
    double sum = 0.0;
    for (int i = 0; i < DRIFT_SRC_TAPS; i++) w[i] = correlation(d->spectrum, pos - (double)i);
    solve(d, w);
    /* Best solution among those that keep a constant level exactly. */
    for (int i = 0; i < DRIFT_SRC_TAPS; i++) sum += w[i];
    for (int i = 0; i < DRIFT_SRC_TAPS; i++) w[i] += d->flat[i] * (1.0 - sum) / d->flat_sum;
}

static void ensure_weights(void)
{
    static Design d;
    if (weights_ready) return;
    design_init(&d, &FULL);
    for (int s = 0; s <= DRIFT_SRC_SUBPH; s++) {
        design_weights(&d, DRIFT_SRC_TAPS - 1 - DRIFT_SRC_LOOKAHEAD + (double)s / DRIFT_SRC_SUBPH, full[s]);
    }
    for (int ahead = 0; ahead < DRIFT_SRC_LOOKAHEAD; ahead++) {
        if (ahead < 2) design_init(&d, ahead ? &SHORT : &NONE);
        for (int s = 0; s <= (ahead > 0 ? 1 : 2) * LATE_SUBPH; s++) {
            design_weights(&d, DRIFT_SRC_TAPS - 1 - ahead + (double)s / LATE_SUBPH, late[ahead][s]);
        }
    }
    weights_ready = 1;
}

static size_t next_pow2(size_t n)
{
    size_t p = 1;
    while (p < n) p <<= 1;
    return p;
}

void drift_src_init_capacity(DriftSrc *s, int channels, size_t min_frames)
{
    ensure_weights();
    if (min_frames < (size_t)DRIFT_SRC_FIFO) min_frames = (size_t)DRIFT_SRC_FIFO;
    size_t cap = next_pow2(min_frames + DRIFT_SRC_TAPS);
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
    /* The frames before the first one count as silence. */
    if (s->buf) {
        size_t ch = (size_t)(s->channels > 0 ? s->channels : 1);
        memset(s->buf + (s->mask + 1 - DRIFT_SRC_TAPS) * ch, 0, DRIFT_SRC_TAPS * ch * sizeof(int32_t));
    }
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

    /* Never overwrite unread frames, nor the past ones the filter still uses. */
    size_t used  = s->avail + DRIFT_SRC_TAPS;
    size_t space = used < cap ? cap - used : 0;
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
    /* Only the lookahead beyond the integer source position of the last output
     * sample is needed; reserving all taps would waste the jitter cushion. */
    double last = s->read_frac + (double)(out_frames - 1u) * step;
    size_t n = (size_t)floor(last) + (size_t)DRIFT_SRC_LOOKAHEAD + 1u;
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
     * the end of the available block the loop below makes do with less
     * lookahead, so a single jitter-buffer packet is still sufficient at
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

    size_t stride = (size_t)ch;
    int    newest = (int)s->avail - 1;

    for (size_t k = 0; k < max_out; k++) {
        double pos   = s->read_frac + (double)k * step;
        int    ridx  = (int)pos;
        int    ahead = newest - ridx;

        const Weights *table = full;
        double         sp    = DRIFT_SRC_SUBPH;
        int            last  = DRIFT_SRC_SUBPH;
        if (ahead >= DRIFT_SRC_LOOKAHEAD) {
            ahead = DRIFT_SRC_LOOKAHEAD;
        } else {
            if (ahead < 0) { /* just past the newest frame */
                ahead = 0;
                ridx  = newest;
            }
            table = late[ahead];
            sp    = LATE_SUBPH;
            last  = (ahead > 0 ? 1 : 2) * LATE_SUBPH;
        }
        sp *= pos - (double)ridx;
        int s0 = (int)sp;
        if (s0 >= last) s0 = last - 1;
        double f = sp - (double)s0;
        if (f > 1.0) f = 1.0;

        /* Weights for this position, shared by all channels. */
        const double *w0 = table[s0], *w1 = table[s0 + 1];
        double        w[DRIFT_SRC_TAPS];
        for (int tap = 0; tap < DRIFT_SRC_TAPS; tap++) w[tap] = w0[tap] + (w1[tap] - w0[tap]) * f;

        /* The mirrored tail keeps the window contiguous, so channels can be
         * filtered pairwise without per-tap wrap checks. */
        size_t         start = (s->read_idx + (size_t)(ridx + ahead) - (DRIFT_SRC_TAPS - 1)) & s->mask;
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
            for (int tap = 0; tap < DRIFT_SRC_TAPS; tap++) a += w[tap] * (double)x[(size_t)tap * stride + (size_t)c];
            planar_out[c][k] = clamp32(a);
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
