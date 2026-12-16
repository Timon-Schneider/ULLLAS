#include "audio.h"
#include "config.h"
#include "network.h"
#include "pcm_proto.h"
#include "plc.h"
#include "fec.h"
#include "ringbuffer.h"
#include "rt_thread.h"
#include "drift_src.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <winsock2.h>
#define sleep_ms(ms) Sleep(ms)
static volatile LONG g_running = 1;
static BOOL WINAPI    ctrl_handler(DWORD type) {
    (void)type;
    InterlockedExchange(&g_running, 0);
    return TRUE;
}
static int g_running_load(void) {
    return (int)InterlockedExchangeAdd(&g_running, 0);
}
#else
#include <unistd.h>
#include <signal.h>
#include <time.h>
#define sleep_ms(ms) usleep((ms) * 1000)
static volatile sig_atomic_t g_running = 1;
static void sig_handler(int sig) {
    (void)sig;
    g_running = 0;
}
static int g_running_load(void) {
    return (int)g_running;
}
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>

static double mono_seconds(void) {
#ifdef _WIN32
    LARGE_INTEGER freq;
    LARGE_INTEGER c;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)freq.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
#endif
}

/* Time-windowed least-squares clock-rate estimator.
 *
 * The original estimator kept a fixed 512-sample window and required 256
 * samples.  That made its latency proportional to buffer size (a 4096-frame
 * buffer at 48 kHz took >40 s to produce its first estimate).  This version
 * uses a fixed wall-clock window, decimates high-rate streams to a bounded
 * sample count, and rejects timing outliers before the final least-squares
 * fit.  The resulting estimate is independent of callback/buffer size and
 * still tracks thermal clock ramps quickly. */
#define RATE_WINDOW_S       4.0
#define RATE_MIN_SPAN_S     0.25
#define RATE_MIN_POINTS     8
#define RATE_MIN_INTERVAL_S 0.008
#define RATE_RECALC_S       0.10
#define RATE_MAX_POINTS     512

typedef struct {
    double t[RATE_MAX_POINTS];
    double f[RATE_MAX_POINTS];
    int    head;           /* oldest slot when count == RATE_MAX_POINTS */
    int    count;
    double last_f;
    double last_sample_t;
    double last_calc_t;
    double rate;
    double slope_unc_ppm;
    int    valid;
} RateEstimator;

static void rate_reset(RateEstimator *e) {
    memset(e, 0, sizeof(*e));
    e->rate          = 1.0;
    e->last_sample_t = -1e300;
    e->last_calc_t   = -1e300;
}

static int cmp_double_asc(const void *a, const void *b) {
    double da = *(const double *)a;
    double db = *(const double *)b;
    return (da > db) - (da < db);
}

static double median_inplace(double *v, int n) {
    qsort(v, (size_t)n, sizeof(double), cmp_double_asc);
    if (n & 1) return v[n / 2];
    return 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

/* Fit y = a + b*u (+ c*u^2) by least squares.   The linear model has lower
 * noise on short/clean windows; the quadratic term is enabled once the
 * window is long enough and removes the lag of a linear clock ramp. */
static int fit_model(const double *u, const double *y, int n, int quadratic,
                     double *a_out, double *b_out, double *c_out,
                     double *var_factor_out) {
    if (n < RATE_MIN_POINTS) return -1;
    double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0;
    double t0 = 0.0, t1 = 0.0, t2 = 0.0;
    for (int i = 0; i < n; i++) {
        double ui = u[i];
        double u2 = ui * ui;
        double yi = y[i];
        s0 += 1.0;
        s1 += ui;
        s2 += u2;
        s3 += u2 * ui;
        s4 += u2 * u2;
        t0 += yi;
        t1 += ui * yi;
        t2 += u2 * yi;
    }
    if (!quadratic) {
        double det = s0 * s2 - s1 * s1;
        if (fabs(det) < 1e-12) return -1;
        double b = (s0 * t1 - s1 * t0) / det;
        double a = (t0 - b * s1) / s0;
        *a_out = a;
        *b_out = b;
        *c_out = 0.0;
        if (var_factor_out) *var_factor_out = s0 / det;
        return 0;
    }
    double m[3][4] = {
        {s0, s1, s2, t0},
        {s1, s2, s3, t1},
        {s2, s3, s4, t2},
    };
    for (int col = 0; col < 3; col++) {
        int pivot = col;
        double best = fabs(m[col][col]);
        for (int r = col + 1; r < 3; r++) {
            double v = fabs(m[r][col]);
            if (v > best) {
                best  = v;
                pivot = r;
            }
        }
        if (best < 1e-12) return -1;
        if (pivot != col) {
            for (int c = col; c < 4; c++) {
                double tmp = m[col][c];
                m[col][c] = m[pivot][c];
                m[pivot][c] = tmp;
            }
        }
        double inv = 1.0 / m[col][col];
        for (int r = col + 1; r < 3; r++) {
            double f = m[r][col] * inv;
            for (int c = col; c < 4; c++) m[r][c] -= f * m[col][c];
        }
    }
    double coef[3];
    for (int r = 2; r >= 0; r--) {
        double v = m[r][3];
        for (int c = r + 1; c < 3; c++) v -= m[r][c] * coef[c];
        coef[r] = v / m[r][r];
    }
    double det3 = s0 * (s2 * s4 - s3 * s3) -
                  s1 * (s1 * s4 - s2 * s3) +
                  s2 * (s1 * s3 - s2 * s2);
    if (fabs(det3) < 1e-12) return -1;
    *a_out = coef[0];
    *b_out = coef[1];
    *c_out = coef[2];
    if (var_factor_out) *var_factor_out = (s0 * s4 - s2 * s2) / det3;
    return 0;
}

static void rate_compute(RateEstimator *e, double now, double nominal_rate) {
    if (e->count < RATE_MIN_POINTS || nominal_rate <= 0.0) return;

    int    start  = (e->count < RATE_MAX_POINTS) ? 0 : e->head;
    double cutoff = now - RATE_WINDOW_S;
    double u[RATE_MAX_POINTS];
    double y[RATE_MAX_POINTS];

    int    n = 0;
    double t_first = 0.0, t_last = 0.0;
    double y0 = 0.0;
    for (int i = 0; i < e->count; i++) {
        int    k  = (start + i) % RATE_MAX_POINTS;
        double tt = e->t[k];
        if (tt < cutoff || tt > now) continue;
        if (n == 0) {
            t_first = tt;
            y0      = e->f[k];
        }
        t_last   = tt;
        /* Normalised u in [-1, 0], with u=0 at the newest sample so the
         * quadratic coefficient removes the lag of a linear clock ramp. */
        u[n] = (tt - now) / RATE_WINDOW_S;
        y[n] = e->f[k] - y0;
        n++;
    }
    if (n < RATE_MIN_POINTS || (t_last - t_first) < RATE_MIN_SPAN_S) return;

    double span = t_last - t_first;
    double a = 0.0, b = 0.0, c = 0.0;
    double var_factor = 0.0;
    int quadratic = 0;
    if (fit_model(u, y, n, 0, &a, &b, &c, &var_factor) != 0) return;
    if (span >= 1.0 && n > 4) {
        double aq = 0.0, bq = 0.0, cq = 0.0;
        double qf = 0.0;
        if (fit_model(u, y, n, 1, &aq, &bq, &cq, &qf) == 0) {
            double rss_lin = 0.0, rss_quad = 0.0;
            for (int i = 0; i < n; i++) {
                double ui = u[i];
                double rl = y[i] - (a + b * ui);
                double rq = y[i] - (aq + bq * ui + cq * ui * ui);
                rss_lin  += rl * rl;
                rss_quad += rq * rq;
            }
            double denom = rss_quad > 1e-12 ? rss_quad : 1e-12;
            double f_stat = ((rss_lin - rss_quad) / 1.0) /
                            (denom / (double)(n - 3));
            /* Use the quadratic term only when it explains a statistically
             * significant trend (a real clock ramp).  For constant clocks
             * the linear fit has lower slope noise. */
            if (f_stat > 25.0) {
                quadratic = 1;
                a = aq;
                b = bq;
                c = cq;
                var_factor = qf;
            }
        }
    }

    /* One-pass outlier guard: only pay for a robust median/MAD refit when
     * a sample is far outside the normal residual spread (e.g. a delayed
     * packet or a scheduler stall).  Clean/ramping streams stay O(N). */
    if (n >= 16) {
        double max_abs = 0.0, sumsq = 0.0;
        for (int i = 0; i < n; i++) {
            double ui = u[i];
            double r = y[i] - (a + b * ui + c * ui * ui);
            double ar = fabs(r);
            if (ar > max_abs) max_abs = ar;
            sumsq += r * r;
        }
        double rms = sqrt(sumsq / (double)n);
        if (max_abs > 5.0 * rms + 1.0) {
            double scratch[RATE_MAX_POINTS];
            for (int i = 0; i < n; i++) {
                double ui = u[i];
                scratch[i] = y[i] - (a + b * ui + c * ui * ui);
            }
            double med = median_inplace(scratch, n);
            for (int i = 0; i < n; i++) scratch[i] = fabs(scratch[i] - med);
            double mad = median_inplace(scratch, n);
            double thresh = 8.0 * 1.4826 * mad;
            if (thresh < 1.0) thresh = 1.0;

            int kept = 0;
            for (int i = 0; i < n; i++) {
                double ui = u[i];
                double r = y[i] - (a + b * ui + c * ui * ui);
                if (fabs(r) > thresh) continue;
                u[kept] = ui;
                y[kept] = y[i];
                kept++;
            }
            if (kept >= RATE_MIN_POINTS) {
                double na, nb, nc, nvf;
                if (fit_model(u, y, kept, quadratic, &na, &nb, &nc, &nvf) == 0) {
                    a = na;
                    b = nb;
                    c = nc;
                    var_factor = nvf;
                    n = kept;
                }
            }
        }
    }

    double rss = 0.0;
    for (int i = 0; i < n; i++) {
        double ui = u[i];
        double r = y[i] - (a + b * ui + c * ui * ui);
        rss += r * r;
    }
    int params = quadratic ? 3 : 2;
    double dof = (double)(n - params);
    double sigma2 = dof > 0.0 ? rss / dof : 0.0;

    /* dy/dt at the newest sample (u = 0) is b / RATE_WINDOW_S. */
    double slope = b / RATE_WINDOW_S;
    double r = slope / nominal_rate;
    if (r > 0.9 && r < 1.1) {
        double sigma_slope = (var_factor > 0.0 && sigma2 > 0.0)
                                 ? sqrt(sigma2 * var_factor) / RATE_WINDOW_S
                                 : 0.0;
        e->rate           = r;
        e->slope_unc_ppm  = sigma_slope / nominal_rate * 1e6;
        e->valid          = 1;
    }
}

static void rate_add(RateEstimator *e, uint64_t frames, double t, double nominal_rate) {
    double f = (double)frames;
    /* Out-of-order network delivery can present an older timestamp; ignore
     * it rather than throwing away the whole rate estimate.  A real sender
     * restart resets the estimator explicitly in rx_reset_stream(). */
    if (e->count > 0 && f <= e->last_f) return;
    e->last_f = f;

    /* Keep the stored series strictly increasing in wall time. */
    if (e->count == 0 || t > e->last_sample_t) {
        if (e->count == 0 || (t - e->last_sample_t) >= RATE_MIN_INTERVAL_S) {
            int idx;
            if (e->count < RATE_MAX_POINTS) {
                idx = e->count;
                e->count++;
            } else {
                idx = e->head;
                e->head = (e->head + 1) % RATE_MAX_POINTS;
            }
            e->t[idx] = t;
            e->f[idx] = f;
            e->last_sample_t = t;
        }
    }

    if ((t - e->last_calc_t) >= RATE_RECALC_S) {
        rate_compute(e, t, nominal_rate);
        e->last_calc_t = t;
    }
}

/* Drift-control loop constants (all time constants in seconds, independent
 * of sample rate and buffer size).  The deadband is expressed as a fraction
 * of one sender block: asynchronous SRC consumption versus packet-quantised
 * arrival hatches a natural one-block sawtooth in FIFO fill that must not be
 * mistaken for clock drift. */
#define DRIFT_BUF_TAU_S             1.00
#define DRIFT_FEED_TAU_S            0.25
#define DRIFT_FEED_MAX_UNC_PPM      60.0
#define DRIFT_P_TAU_S               3.00
/* Bound the below-target safety trim so escaping a low-fill startup state
 * does not overshoot the pitch gate; feed-forward still tracks real drift. */
#define DRIFT_P_POS_MAX             0.0005
#define DRIFT_RATIO_TAU_S           0.15
#define DRIFT_MAX_RATIO_DEV         0.02
#define DRIFT_RATIO_SLEW_PER_S      0.01
#define DRIFT_FEED_SNAP             50e-6
#define DRIFT_BUF_DEADBAND_FRAC     0.80
/* Slow leaky DC-centering loop.  It removes a persistent buffer-centre offset
 * inside the packet-sawtooth deadband without chasing the sawtooth itself.
 * Gain scales inversely with sample_rate * buffer_size so the time constant is
 * independent of sample rate and larger buffers move more gently. */
#define DRIFT_CENTER_KI             1.25
#define DRIFT_CENTER_LEAK_S         5.00
#define DRIFT_CENTER_MAX            0.001   /* +/-1000 ppm */

/*
 * v2 architecture:
 *   - Sender: the audio callback packs and sends UDP packets directly.
 *     No more userland ring buffer + semaphore. This removes a thread
 *     hop's worth of jitter on every audio period.
 *   - Receiver: a network thread receives, optionally runs FEC reorder,
 *     applies PLC for losses, and writes interleaved frames to a ring
 *     buffer. The audio callback drains the ring buffer.
 *
 * Status printing happens on the main thread, which sleeps between
 * reports.
 */

/* Must stay larger than the maximum jitter target (8 packets * 4096
 * frames = 32768) plus a burst of arrivals; otherwise a large-buffer/small-
 * jitter configuration pins the ring full and silently drops incoming
 * packets. 65536 frames is ~1.36 s at 48 kHz. */
#define RX_RB_FRAMES 65536
#define STATUS_INTERVAL_S 2
/* A hostile or very stale seq jump must not make the receive loop spend
 * minutes writing concealment frames into a 16k-frame ring.  If the gap is
 * larger than this, treat it as a stream discontinuity and re-prime. */
#define RX_MAX_GAP_FILL_PACKETS 4096u

#ifdef HAS_ASIO
extern AudioBackend *asio_backend_create(void);
#endif
#ifdef HAS_COREAUDIO
extern AudioBackend *coreaudio_backend_create(void);
#endif
#ifdef HAS_JACK
extern AudioBackend *jack_backend_create(void);
#endif
#ifdef ULLLAS_TEST_BACKEND
extern AudioBackend *test_backend_create(void);
extern int           test_backend_should_stop(void);
extern double        test_backend_now_seconds(void);
extern double        test_backend_rx_timestamp(double now);
#endif

static int app_should_run(void) {
#ifdef ULLLAS_TEST_BACKEND
    if (test_backend_should_stop()) return 0;
#endif
    return g_running_load();
}

#ifdef ULLLAS_TEST_BACKEND
static void test_stats_write(const char *path, const char *json) {
    if (!path || !*path) return;
    FILE *f = fopen(path, "w");
    if (!f) {
        fprintf(stderr, "test stats: cannot write '%s'\n", path);
        return;
    }
    fputs(json, f);
    fputc('\n', f);
    fclose(f);
}

static void test_stats_append(const char *path, const char *json) {
    if (!path || !*path) return;
    FILE *f = fopen(path, "a");
    if (!f) return;
    fputs(json, f);
    fputc('\n', f);
    fclose(f);
}

static void test_mark_ready(void) {
    const char *path = getenv("ULLLAS_TEST_READY");
    if (!path || !*path) return;
    FILE *f = fopen(path, "w");
    if (!f) return;
    fputs("ready\n", f);
    fclose(f);
}
#endif

/* ----------------------------------------------------------------------
 *  Sender
 * ---------------------------------------------------------------------- */

typedef struct {
    Config       *cfg;
    UdpSender     tx;
    AudioBackend *audio;
    int           channels;
    int           buffer_size;
    int           sample_rate;
    /* Stats. Audio callback writes, status thread reads - stale OK. */
    volatile uint64_t total_frames_tx;
    volatile uint64_t total_send_errors;
    volatile int32_t  peak_level;
    int               verbose;
} SenderState;

static int32_t compute_peak_planar(const int32_t *const *bufs, int channels, int samples) {
    int32_t peak = 0;
    for (int ch = 0; ch < channels; ch++) {
        for (int i = 0; i < samples; i++) {
            int32_t v = bufs[ch][i];
            if (v < 0) v = -v;
            if (v > peak) peak = v;
        }
    }
    return peak;
}

static int sender_callback(const int32_t *const *inputs, int32_t *const *outputs, int nframes, void *userdata) {
    SenderState *st = (SenderState *)userdata;
    (void)outputs;

    /* The hottest path in the program: pack and sendto, in the audio
     * driver's real-time thread. No locks, no allocations, no I/O. */
    udp_sender_send_planar(&st->tx, inputs, st->channels, nframes);

    if (st->verbose) {
        st->peak_level = compute_peak_planar(inputs, st->channels, nframes);
    }
    st->total_frames_tx   = st->tx.total_frames_tx;
    st->total_send_errors = st->tx.total_send_errors;
    return 0;
}

/* ----------------------------------------------------------------------
 *  Receiver
 * ---------------------------------------------------------------------- */

#define RX_REORDER_SLOTS 64

typedef struct {
    int      used;
    uint32_t seq;
    uint16_t num_samples;
    uint64_t timestamp;
    double   arrival;
    size_t   payload_len;
} RxPendingPacket;

typedef struct {
    Config       *cfg;
    RingBuffer    rb;
    UdpReceiver   rx;
    AudioBackend *audio;

    int channels;
    int buffer_size;
    int sample_rate;
    int bit_depth;

    int jitter_target_frames;

    PlcState   plc;
    FecRxState fec;
    int        fec_enabled;

    int started;

    /* For loss / dup / reorder detection on the non-FEC fast path. */
    uint32_t last_emitted_seq;
    int      have_last_seq;
    uint64_t last_emitted_timestamp; /* sender frame counter at end of last payload */
    int      have_last_timestamp;
    int      drift_comp_enabled;
    /* Set by the network thread on sender restart; consumed by the
     * audio callback (single-threaded with the SRC state). */
    int      src_reset_pending;

    /* Drift compensation via sample-rate conversion. */
    DriftSrc        src;
    volatile double src_ratio;
    size_t          src_target_frames;
    RateEstimator   tx_rate;
    RateEstimator   rx_rate;
    uint64_t        audio_frames;
    double          buf_smooth;
    double          feed_smooth;
    double          drift_center_i;
    int             drift_ctrl_init;
    int             drift_feed_ready;
    int32_t        *src_buf;
    size_t          src_buf_frames;

    /* Pre-allocated unpacking scratch (interleaved int32). Sized for the
     * largest single packet (MTU-driven). */
    int32_t *unpack_scratch;
    size_t   unpack_scratch_frames;

    /* Small reorder buffer for the non-FEC receive path.  In-order traffic
     * is emitted immediately (zero added latency); when a gap appears,
     * later packets are held briefly so a reordered packet can still be
     * delivered in sequence. */
    RxPendingPacket pending[RX_REORDER_SLOTS];
    uint8_t        *pending_payload;
    size_t          pending_stride;
    double          reorder_timeout_s;
    int             reorder_active; /* enabled once a late packet is observed */

    /* Stats. */
    uint64_t total_frames_rx;
    uint64_t total_packets_rx;
    uint64_t total_packets_lost;
    uint64_t total_dups;
    uint64_t total_reorders;
    uint64_t total_recovered;
    uint64_t fec_data_rx;
    uint64_t fec_parity_rx;
    int      underruns;
    uint64_t src_starved;
    int32_t  peak_level;

    double buf_display;
    size_t buf_min;
    size_t buf_max;

    /* Test-only high-rate buffer/pitch telemetry. */
    FILE    *telemetry;
    double   telemetry_start;
    uint64_t telemetry_frames;
    uint64_t telemetry_lines;
} ReceiverState;

static int32_t compute_peak_interleaved(const int32_t *interleaved, int channels, int frames) {
    int32_t peak  = 0;
    size_t  total = (size_t)channels * (size_t)frames;
    for (size_t i = 0; i < total; i++) {
        int32_t v = interleaved[i];
        if (v < 0) v = -v;
        if (v > peak) peak = v;
    }
    return peak;
}

static int receiver_callback(const int32_t *const *inputs, int32_t *const *outputs, int nframes, void *userdata) {
    ReceiverState *st = (ReceiverState *)userdata;
    (void)inputs;

    size_t avail = rb_available_read_frames(&st->rb);

    st->audio_frames += (uint64_t)nframes;
    if (st->drift_comp_enabled) {
        double rx_ts = mono_seconds();
#ifdef ULLLAS_TEST_BACKEND
        rx_ts = test_backend_rx_timestamp(rx_ts);
#endif
        rate_add(&st->rx_rate, st->audio_frames, rx_ts, (double)st->sample_rate);
    }

#ifdef ULLLAS_TEST_BACKEND
    if (st->telemetry) {
        double now = test_backend_now_seconds();
        size_t fifo = st->drift_comp_enabled ? drift_src_avail(&st->src) : 0;
        fprintf(st->telemetry,
                "{\"t\":%.6f,\"abs\":%.6f,\"frame\":%llu,\"nframes\":%d,\"avail\":%zu,\"fifo\":%zu,"
                "\"total\":%zu,\"target\":%d,\"started\":%d,\"drift\":%d,\"ratio\":%.9f,"
                "\"tx_rate\":%.9f,\"rx_rate\":%.9f,\"tx_unc\":%.3f,\"rx_unc\":%.3f,"
                "\"underruns\":%d,\"src_starved\":%llu}\n",
                now - st->telemetry_start, now, (unsigned long long)st->telemetry_frames, nframes,
                avail, fifo, avail + fifo, st->jitter_target_frames, st->started,
                st->drift_comp_enabled, st->src_ratio, st->tx_rate.rate, st->rx_rate.rate,
                st->tx_rate.slope_unc_ppm, st->rx_rate.slope_unc_ppm,
                st->underruns, (unsigned long long)st->src_starved);
        st->telemetry_lines++;
    }
    st->telemetry_frames += (uint64_t)nframes;
#endif

    /* Track min/max from the audio callback's perspective — this is the
     * honest buffer fill that the callback actually sees before consuming. */
    if (avail < st->buf_min) st->buf_min = avail;
    if (avail > st->buf_max) st->buf_max = avail;

    if (!st->started) {
        /* Prime the configured jitter target plus the first output block:
         * the callback immediately consumes one block.  After that first
         * callback the ring (plus SRC FIFO in drift mode) holds exactly the
         * configured jitter target, regardless of drift mode.  Using the
         * same priming rule for both paths avoids an extra packet of
         * startup latency when drift-comp is enabled. */
        size_t start_frames = (size_t)st->jitter_target_frames + (size_t)nframes;
        if (avail >= start_frames) {
            st->started = 1;
        } else {
            for (int ch = 0; ch < st->channels; ch++) {
                memset(outputs[ch], 0, (size_t)nframes * sizeof(int32_t));
            }
            return 0;
        }
    }

    if (st->drift_comp_enabled) {
        if (st->src_reset_pending) {
            drift_src_reset(&st->src);
            st->src_ratio         = 1.0;
            st->buf_smooth        = (double)st->jitter_target_frames + (double)nframes;
            st->feed_smooth       = 1.0;
            st->drift_center_i    = 0.0;
            st->drift_ctrl_init   = 0;
            st->drift_feed_ready  = 0;
            st->src_reset_pending = 0;
        }

        {
            const double max_dev  = DRIFT_MAX_RATIO_DEV;
            const double sample_rate = (double)st->sample_rate;
            double dt = (sample_rate > 0.0) ? ((double)nframes / sample_rate) : 0.0;

            /* `avail` is measured before this callback consumes its output
             * block, so the steady-state total includes the newly arrived
             * packet on top of the configured jitter target.  Targeting the
             * pre-consume level keeps the actual retained delay at exactly
             * jitter_target_frames instead of an accidental extra packet. */
            double target = (double)st->jitter_target_frames + (double)nframes;
            /* The SRC FIFO is part of the total buffered audio.  Looking at
             * the ring alone makes the controller think the buffer is always
             * empty, so it keeps raising the ratio and bends the pitch. */
            double buffered = (double)avail + (double)drift_src_avail(&st->src);

            if (!st->drift_ctrl_init) {
                st->buf_smooth       = buffered;
                st->feed_smooth      = 1.0;
                st->drift_center_i   = 0.0;
                st->drift_feed_ready = 0;
                st->drift_ctrl_init  = 1;
            }

            /* Time-based low-pass on the total buffered audio.  Its time
             * constant is independent of sample rate and buffer size. */
            if (dt > 0.0) {
                double ab = 1.0 - exp(-dt / DRIFT_BUF_TAU_S);
                st->buf_smooth += ab * (buffered - st->buf_smooth);
            }

            /* Robust feed-forward sender/receiver clock ratio.  Only accept
             * an estimate when the fit uncertainty is low: desktop scheduler
             * jitter (or a stalled callback/network thread) makes short-window
             * rate fits temporarily biased by thousands of ppm.  Freezing the
             * last confident estimate keeps the safety trim in charge until
             * the estimator settles again, instead of chasing corrupted rate
             * data into a buffer-emptying limit cycle.  The first confident
             * estimate is applied immediately (bounded by the ratio slew
             * limiter) so startup does not waste half a second at ratio=1
             * while a large relative drift fills/drains the buffer. */
            if (st->tx_rate.valid && st->rx_rate.valid) {
                double feed_raw = st->rx_rate.rate / st->tx_rate.rate;
                if (fabs(feed_raw - 1.0) < DRIFT_FEED_SNAP) feed_raw = 1.0;
                int confident =
                    st->tx_rate.slope_unc_ppm < DRIFT_FEED_MAX_UNC_PPM &&
                    st->rx_rate.slope_unc_ppm < DRIFT_FEED_MAX_UNC_PPM;
                if (confident && feed_raw >= 1.0 - max_dev &&
                    feed_raw <= 1.0 + max_dev) {
                    if (!st->drift_feed_ready) {
                        st->feed_smooth      = feed_raw;
                        st->drift_feed_ready = 1;
                    } else if (dt > 0.0) {
                        double af = 1.0 - exp(-dt / DRIFT_FEED_TAU_S);
                        st->feed_smooth += af * (feed_raw - st->feed_smooth);
                    }
                }
            }

            /* Safety trim around the feed-forward ratio.
             *
             * Positive error means fill is below target -> raise the SRC
             * ratio (consume fewer input frames per output frame).  The
             * proportional trim is inactive inside a deadband of most of one
             * sender block so it never chases the natural one-block
             * fractional-SRC versus packet-arrival sawtooth.  Outside the
             * deadband it prevents underflow/overflow if the feed-forward
             * estimate lags a ramp or drifts.  The slow leaky integral below
             * removes any persistent DC centre offset that would otherwise
             * stay frozen inside the deadband. */
            double raw_err = target - st->buf_smooth;
            double dead = DRIFT_BUF_DEADBAND_FRAC * (double)st->buffer_size;
            double err = 0.0;
            /* Keep the old wide deadband on the high-fill side so correct
             * runs with extra headroom are untouched, but do not ignore a
             * fill deficit: jitter=1 needs the full retained packet to ride
             * out a packet-arrival boundary without extra buffering. */
            if (raw_err > 0.0) err = raw_err;
            else if (raw_err < -dead) err = raw_err + dead;

            double kp = 1.0 / (sample_rate * DRIFT_P_TAU_S);
            double pterm = kp * err;
            if (pterm > DRIFT_P_POS_MAX) pterm = DRIFT_P_POS_MAX;

            /* Slow leaky integral removes a DC centre offset left inside the
             * deadband while the proportional trim handles safety excursions.
             * The leak makes the correction a bounded transient pulse that
             * returns to the pure feed-forward ratio after recentering. */
            double block_frames = (st->buffer_size > 0) ? (double)st->buffer_size : 1.0;
            double ki = DRIFT_CENTER_KI / (sample_rate * block_frames);
            double inew = st->drift_center_i +
                          (ki * raw_err - st->drift_center_i / DRIFT_CENTER_LEAK_S) * dt;
            if (inew > DRIFT_CENTER_MAX) inew = DRIFT_CENTER_MAX;
            if (inew < -DRIFT_CENTER_MAX) inew = -DRIFT_CENTER_MAX;

            double wanted = st->feed_smooth + pterm + inew;
            if (wanted > 1.0 + max_dev) wanted = 1.0 + max_dev;
            if (wanted < 1.0 - max_dev) wanted = 1.0 - max_dev;

            /* Conditional integration (anti-windup). */
            if (!((wanted >= 1.0 + max_dev && raw_err > 0.0) ||
                  (wanted <= 1.0 - max_dev && raw_err < 0.0))) {
                st->drift_center_i = inew;
            }

            /* Smooth, slew-limited ratio update.  This removes estimator
             * ripple from the audible sample-rate ratio while still adapting
             * quickly enough to track real drift and ramps. */
            double ratio = st->src_ratio;
            if (!(wanted == 1.0 && ratio == 1.0)) {
                double ar = (dt > 0.0) ? (1.0 - exp(-dt / DRIFT_RATIO_TAU_S)) : 1.0;
                double next = ratio + ar * (wanted - ratio);
                double max_step = DRIFT_RATIO_SLEW_PER_S * dt;
                if (next > ratio + max_step) next = ratio + max_step;
                if (next < ratio - max_step) next = ratio - max_step;
                if (next > 1.0 + max_dev) next = 1.0 + max_dev;
                if (next < 1.0 - max_dev) next = 1.0 - max_dev;
                if (fabs(next - 1.0) < 1e-9) next = 1.0;
                st->src_ratio = next;
            }
            drift_src_set_ratio(&st->src, st->src_ratio);
        }

        /* Read only what the SRC needs to keep its filter history plus the
         * current output block fed.  This keeps the ring and FIFO levels
         * stable instead of indefinitely shifting frames from the ring into
         * the FIFO whenever the two clocks differ slightly. */
        size_t want = drift_src_input_needed(&st->src, (size_t)nframes);
        size_t fifo_avail = drift_src_avail(&st->src);
        size_t needed = want > fifo_avail ? want - fifo_avail : 0;
        if (needed > st->src_buf_frames) needed = st->src_buf_frames;
        if (needed > avail) needed = avail;
        if (needed > 0) {
            size_t read = rb_read_interleaved(&st->rb, st->src_buf, needed);
            if (read > 0) {
                drift_src_push(&st->src, st->src_buf, read);
            }
        }

        size_t produced = 0;
        drift_src_process(&st->src, outputs, (size_t)nframes, &produced);
        if (produced < (size_t)nframes) {
            st->src_starved++;
            st->underruns++;
            /* A packet-arrival hiccup can consume the one-packet cushion.
             * Do not keep consuming at a depleted fill level: re-prime the
             * configured jitter target exactly like startup before resuming.
             * This restores the cushion in full instead of waiting for the
             * slow drift trim to rebuild it over many seconds. */
            st->started = 0;
            st->src_reset_pending = 1;
        }
        return 0;
    }

    size_t read = rb_read(&st->rb, outputs, (size_t)nframes);
    if (read < (size_t)nframes) {
        size_t missing = (size_t)nframes - read;
        for (int ch = 0; ch < st->channels; ch++) {
            memset(outputs[ch] + read, 0, missing * sizeof(int32_t));
        }
        st->underruns++;
        /* Static-jitter re-prime: empty ring means we need to wait for
         * the configured jitter target before audio resumes. The user
         * chose this jitter size; we honor it consistently. */
        st->started = 0;
    }
    return 0;
}

/* Compute the expected payload byte-count for a packet. */
static size_t expected_payload_bytes(int channels, int bit_depth, int num_samples) {
    return (size_t)num_samples * (size_t)channels * (size_t)pcm_bytes_per_sample(bit_depth);
}

static void rx_pending_clear(ReceiverState *st) {
    for (int i = 0; i < RX_REORDER_SLOTS; i++) st->pending[i].used = 0;
}

static int rx_restart_jump(const ReceiverState *st, uint32_t seq) {
    if (!st->have_last_seq) return 0;
    int32_t diff = (int32_t)(seq - st->last_emitted_seq);
    if (diff >= 0) return 0;
    uint32_t back = (diff == INT32_MIN) ? 0x80000000u : (uint32_t)(-diff);
    /* A normal reorder is only a handful of packets.  A sender restart
     * resets its sequence counter to 0 (or a very small number) even when
     * the previous stream was only a fraction of a second old, so detect
     * both huge jumps and small restarts near sequence 0. */
    return (diff < -4096) || (seq < 64u && back > 8u);
}

static void rx_reset_stream(ReceiverState *st) {
    st->have_last_seq         = 0;
    st->last_emitted_seq      = 0;
    st->have_last_timestamp   = 0;
    st->last_emitted_timestamp = 0;
    rate_reset(&st->tx_rate);
    rb_reset(&st->rb);
    st->started = 0;
    rx_pending_clear(st);
    st->reorder_active = 0;
    /* The drift SRC cursor must be re-primed too, otherwise it keeps
     * reading from a desynced position. Flag it and let the audio callback
     * do the reset - the SRC state is not atomic and this runs on the
     * network thread. */
    st->src_reset_pending = st->drift_comp_enabled;
}

static void rx_conceal_block(ReceiverState *st, uint16_t fill_len) {
    if (fill_len == 0) fill_len = (uint16_t)st->buffer_size;
    if (fill_len > st->unpack_scratch_frames) fill_len = (uint16_t)st->unpack_scratch_frames;
    plc_conceal(&st->plc, (size_t)fill_len, st->unpack_scratch);
    rb_write_interleaved(&st->rb, st->unpack_scratch, (size_t)fill_len);
    st->total_frames_rx += (uint64_t)fill_len;
}

/* Conceal an exact number of missing frames, splitting into scratch-sized
 * calls so PLC fade state still advances continuously. */
static void rx_conceal_frames(ReceiverState *st, uint64_t frames) {
    while (frames > 0) {
        size_t chunk = (size_t)frames;
        if (chunk > st->unpack_scratch_frames) chunk = st->unpack_scratch_frames;
        if (chunk == 0) break;
        uint16_t fill_len = (uint16_t)chunk;
        rx_conceal_block(st, fill_len);
        frames -= (uint64_t)chunk;
    }
}

/* Determine how many frames a sequence gap actually represents.  The
 * sender's frame timestamp gives the exact count even when MTU chunking
 * produces packets of slightly different sizes (e.g. 241 -> 121+120);
 * using the next packet's num_samples would otherwise shift the timeline
 * by one frame per lost packet.  Falls back to packet-count * nominal size
 * for malformed/hostile timestamp jumps. */
static uint64_t rx_gap_frames(const ReceiverState *st, uint32_t missing_packets, uint16_t fallback_frames,
                              uint64_t timestamp, int have_timestamp) {
    uint64_t fallback = (uint64_t)missing_packets * (uint64_t)fallback_frames;
    if (have_timestamp && st->have_last_timestamp && timestamp > st->last_emitted_timestamp) {
        uint64_t diff = timestamp - st->last_emitted_timestamp;
        uint64_t cap  = fallback * 2u + 64u;
        if (diff <= cap && diff <= (uint64_t)RX_RB_FRAMES) return diff;
    }
    return fallback;
}

/* Unpack one normal data payload and append it to the playback ring. */
static void rx_deliver_payload(ReceiverState *st, uint32_t seq, uint16_t num_samples, const uint8_t *payload,
                               size_t payload_len, uint64_t timestamp, int have_timestamp) {
    size_t want_bytes = expected_payload_bytes(st->channels, st->bit_depth, num_samples);
    if (num_samples > st->unpack_scratch_frames) {
        num_samples = (uint16_t)st->unpack_scratch_frames;
        want_bytes  = expected_payload_bytes(st->channels, st->bit_depth, num_samples);
    }
    if (want_bytes > payload_len) want_bytes = payload_len;
    size_t n = pcm_unpack_interleaved(payload, want_bytes, st->channels, st->bit_depth, st->unpack_scratch,
                                      (int)st->unpack_scratch_frames);
    if (have_timestamp) {
        st->last_emitted_timestamp = timestamp + (uint64_t)n;
        st->have_last_timestamp    = 1;
    }
    if (n == 0) {
        st->last_emitted_seq = seq;
        st->have_last_seq    = 1;
        return;
    }
    plc_observe_packet(&st->plc, st->unpack_scratch, (int)n);

    rb_write_interleaved(&st->rb, st->unpack_scratch, n);
    st->total_frames_rx += (uint64_t)n;
    st->total_packets_rx++;

    if (st->cfg->verbose) {
        int32_t p = compute_peak_interleaved(st->unpack_scratch, st->channels, (int)n);
        if (p > st->peak_level) st->peak_level = p;
    }

    st->last_emitted_seq = seq;
    st->have_last_seq    = 1;
}

/* Called for each "emitted" packet (data, FEC-recovered, or unrecoverable). */
static void rx_emit_packet(uint32_t seq, uint16_t num_samples, const uint8_t *payload, int recovered, void *userdata) {
    ReceiverState *st = (ReceiverState *)userdata;

    if (recovered) st->total_recovered++;

    if (st->have_last_seq) {
        int32_t diff = (int32_t)(seq - st->last_emitted_seq);
        if (rx_restart_jump(st, seq)) {
            rx_reset_stream(st);
        } else if (diff == 0) {
            st->total_dups++;
            return;
        } else if (diff < 0) {
            st->total_reorders++;
            return;
        }
    }

    /* Unrecoverable loss reported by FEC: PLC-fill for this slot too. */
    if (payload == NULL) {
        uint16_t fill_len = num_samples;
        if (fill_len == 0) fill_len = (uint16_t)st->buffer_size;
        if (fill_len > st->unpack_scratch_frames) fill_len = (uint16_t)st->unpack_scratch_frames;
        rx_conceal_block(st, fill_len);
        st->total_packets_lost++;
        st->total_packets_rx++;
        st->last_emitted_seq = seq;
        st->have_last_seq    = 1;
        return;
    }

    rx_deliver_payload(st, seq, num_samples, payload,
                       expected_payload_bytes(st->channels, st->bit_depth, num_samples), 0, 0);
}

/* ------------------------- non-FEC reorder buffer ----------------------- */

static int rx_pending_find(const ReceiverState *st, uint32_t seq) {
    for (int i = 0; i < RX_REORDER_SLOTS; i++) {
        if (st->pending[i].used && st->pending[i].seq == seq) return i;
    }
    return -1;
}

static int rx_pending_store(ReceiverState *st, uint32_t seq, uint16_t num_samples, uint64_t timestamp,
                            const uint8_t *payload, size_t payload_len, double now) {
    int slot = -1;
    for (int i = 0; i < RX_REORDER_SLOTS; i++) {
        if (!st->pending[i].used) {
            slot = i;
            break;
        }
    }
    if (slot < 0) return -1;
    size_t stride = st->pending_stride;
    uint8_t *dst  = st->pending_payload + (size_t)slot * stride;
    memset(dst, 0, stride);
    size_t copy = payload_len < stride ? payload_len : stride;
    if (payload && copy > 0) memcpy(dst, payload, copy);
    st->pending[slot].used        = 1;
    st->pending[slot].seq         = seq;
    st->pending[slot].num_samples = num_samples;
    st->pending[slot].timestamp   = timestamp;
    st->pending[slot].arrival     = now;
    st->pending[slot].payload_len = copy;
    return slot;
}

/* Emit concealment for a timed-out gap and then release consecutive
 * pending packets starting at the next expected sequence. */
static int rx_pending_release(ReceiverState *st, double now, int force_expire) {
    int progress = 0;
    for (;;) {
        if (!st->have_last_seq) break;
        uint32_t expected = st->last_emitted_seq + 1u;

        /* Release the next in-order packet if it is already buffered. */
        int idx = rx_pending_find(st, expected);
        if (idx >= 0) {
            uint32_t seq  = st->pending[idx].seq;
            uint16_t ns   = st->pending[idx].num_samples;
            uint64_t ts   = st->pending[idx].timestamp;
            uint8_t *pl   = st->pending_payload + (size_t)idx * st->pending_stride;
            size_t    len = st->pending[idx].payload_len;
            st->pending[idx].used = 0;
            rx_deliver_payload(st, seq, ns, pl, len, ts, 1);
            progress = 1;
            continue;
        }

        /* No packet for `expected`.  Find the nearest future pending packet
         * and the oldest wait among buffered packets. */
        int      future_idx = -1;
        int32_t  future_diff = 0;
        double   oldest = now;
        for (int i = 0; i < RX_REORDER_SLOTS; i++) {
            if (!st->pending[i].used) continue;
            int32_t d = (int32_t)(st->pending[i].seq - expected);
            if (d > 0 && (future_idx < 0 || d < future_diff)) {
                future_idx  = i;
                future_diff = d;
            }
            if (st->pending[i].arrival < oldest) oldest = st->pending[i].arrival;
        }
        if (future_idx < 0) break;
        if (!force_expire && (now - oldest) < st->reorder_timeout_s) break;

        uint32_t missing = (uint32_t)future_diff;
        uint16_t fill_len = st->pending[future_idx].num_samples;
        if (fill_len == 0) fill_len = (uint16_t)st->buffer_size;
        if (fill_len > st->unpack_scratch_frames) fill_len = (uint16_t)st->unpack_scratch_frames;
        uint32_t max_fill = (uint32_t)(RX_RB_FRAMES / (fill_len ? fill_len : 1));
        if (max_fill > RX_MAX_GAP_FILL_PACKETS) max_fill = RX_MAX_GAP_FILL_PACKETS;
        if (missing > max_fill) {
            rx_reset_stream(st);
            return 1;
        }
        uint64_t missing_frames = rx_gap_frames(st, missing, fill_len,
                                               st->pending[future_idx].timestamp, 1);
        rx_conceal_frames(st, missing_frames);
        st->total_packets_lost += missing;
        st->total_packets_rx += missing;
        st->last_emitted_seq = expected + missing - 1u;
        st->have_last_seq    = 1;
        progress = 1;
    }
    return progress;
}

static void rx_handle_nonfec_packet(ReceiverState *st, uint32_t seq, uint16_t num_samples, uint64_t timestamp,
                                    const uint8_t *payload, size_t payload_len, double now) {
    if (st->have_last_seq) {
        if (rx_restart_jump(st, seq)) {
            rx_reset_stream(st);
        } else {
            int32_t diff = (int32_t)(seq - st->last_emitted_seq);
            if (diff == 0) {
                st->total_dups++;
                return;
            }
            if (diff < 0) {
                if (rx_pending_find(st, seq) >= 0) {
                    st->total_dups++;
                } else {
                    st->total_reorders++;
                    /* A packet that was thought lost just arrived late:
                     * the path is reordering.  Enable the short reorder
                     * hold for subsequent gaps (in-order loss-only links
                     * stay zero-delay). */
                    st->reorder_active = 1;
                }
                return;
            }
        }
    }
    if (rx_pending_find(st, seq) >= 0) {
        st->total_dups++;
        return;
    }

    if (!st->have_last_seq) {
        rx_deliver_payload(st, seq, num_samples, payload, payload_len, timestamp, 1);
        rx_pending_release(st, now, 0);
        return;
    }

    int32_t gap = (int32_t)(seq - st->last_emitted_seq);
    if (!st->reorder_active) {
        /* No reordering seen on this stream: handle gaps immediately with
         * concealment instead of adding waiting latency to loss-only paths. */
        if (gap > 1) {
            st->total_reorders++;
            uint32_t missing  = (uint32_t)(gap - 1);
            uint16_t fill_len = num_samples;
            if (fill_len == 0) fill_len = (uint16_t)st->buffer_size;
            if (fill_len > st->unpack_scratch_frames) fill_len = (uint16_t)st->unpack_scratch_frames;
            uint32_t max_fill = (uint32_t)(RX_RB_FRAMES / (fill_len ? fill_len : 1));
            if (max_fill > RX_MAX_GAP_FILL_PACKETS) max_fill = RX_MAX_GAP_FILL_PACKETS;
            if (missing > max_fill) {
                rx_reset_stream(st);
            } else {
                uint64_t missing_frames = rx_gap_frames(st, missing, fill_len, timestamp, 1);
                rx_conceal_frames(st, missing_frames);
                st->total_packets_lost += missing;
                st->total_packets_rx += missing;
                st->last_emitted_seq = seq - 1u;
                st->have_last_seq    = 1;
            }
        }
        rx_deliver_payload(st, seq, num_samples, payload, payload_len, timestamp, 1);
        rx_pending_release(st, now, 0);
        return;
    }

    if (gap > 1) st->total_reorders++;

    int slot = rx_pending_store(st, seq, num_samples, timestamp, payload, payload_len, now);
    if (slot < 0) {
        /* Reorder buffer full: force the oldest gap out so the stream can
         * continue instead of dropping packets indefinitely. */
        rx_pending_release(st, now, 1);
        slot = rx_pending_store(st, seq, num_samples, timestamp, payload, payload_len, now);
        if (slot < 0) return;
    }
    rx_pending_release(st, now, 0);
}

/* ----------------------------------------------------------------------
 *  Common helpers
 * ---------------------------------------------------------------------- */

static AudioBackend *create_audio_backend(const Config *cfg) {
    AudioBackend *ab = NULL;
#ifdef ULLLAS_TEST_BACKEND
    if (strcmp(cfg->backend, "null") == 0) ab = test_backend_create();
#endif
#ifdef HAS_ASIO
    if (!ab && strcmp(cfg->backend, "asio") == 0) ab = asio_backend_create();
#endif
#ifdef HAS_COREAUDIO
    if (!ab && strcmp(cfg->backend, "coreaudio") == 0) ab = coreaudio_backend_create();
#endif
#ifdef HAS_JACK
    if (!ab && strcmp(cfg->backend, "jack") == 0) ab = jack_backend_create();
#endif
    if (!ab) {
        fprintf(stderr, "No supported backend available for '%s'\n", cfg->backend);
        return NULL;
    }
    ab->client_name = cfg->client_name;
    return ab;
}

/* ----------------------------------------------------------------------
 *  Sender main
 * ---------------------------------------------------------------------- */

static int run_sender(Config *cfg) {
    SenderState st;
    memset(&st, 0, sizeof(st));
    st.cfg         = cfg;
    st.channels    = cfg->in_channel_count;
    st.buffer_size = (int)cfg->buffer_size;
    st.verbose     = cfg->verbose ? 1 : 0;

    st.audio = create_audio_backend(cfg);
    if (!st.audio) return -1;

    if (st.audio->vtable->init(st.audio, cfg->device_name, cfg->sample_rate, st.channels, 0,
                                cfg->in_channel_map, NULL, (int)cfg->buffer_size,
                                sender_callback, &st) != 0) {
        fprintf(stderr, "Failed to init audio\n");
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        return -1;
    }

    st.buffer_size = st.audio->buffer_size;
    if ((unsigned int)st.buffer_size != cfg->buffer_size) {
        fprintf(stderr, "Warning: requested buffer size %u, driver uses %d\n", cfg->buffer_size, st.buffer_size);
    }
    st.sample_rate = (int)st.audio->sample_rate;
    if ((unsigned int)st.sample_rate != cfg->sample_rate) {
        fprintf(stderr, "Warning: requested sample rate %u, driver uses %d\n", cfg->sample_rate, st.sample_rate);
    }

    int fec = cfg->fec_group_size > 0 ? (int)cfg->fec_group_size : 0;
    if (udp_sender_init(&st.tx, cfg->target_addr, cfg->port, cfg->iface_addr, cfg->use_multicast, st.sample_rate,
                        st.channels, (int)cfg->bit_depth, st.buffer_size, fec) != 0) {
        fprintf(stderr, "Failed to init network sender\n");
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        return -1;
    }

    /* Audio callback is about to start running. Lock memory before that. */
    rt_lock_memory();

    if (st.audio->vtable->start(st.audio) != 0) {
        fprintf(stderr, "Failed to start audio\n");
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        udp_sender_destroy(&st.tx);
        return -1;
    }
#ifdef ULLLAS_TEST_BACKEND
    test_mark_ready();
#endif

    fprintf(stderr, "ULLLAS sender: %d ch @ %u Hz, %u-bit, buffer %u -> %s%s\n", st.channels, (unsigned)st.sample_rate,
            cfg->bit_depth, (unsigned)st.buffer_size, cfg->target_addr, fec > 0 ? " [FEC]" : "");
#ifdef _WIN32
    fprintf(stderr, "Configure ASIO4ALL tray icon to enable your input device.\n");
#endif

    /* Main thread just prints status and sleeps; the audio callback owns
     * the hot path. */
    uint64_t last_status_frames = 0;
    time_t   last_status_time   = time(NULL);
    time_t   suite_start_time   = last_status_time;
    (void)suite_start_time;
    while (app_should_run()) {
        sleep_ms(200);
        time_t now = time(NULL);
        if (now - last_status_time < STATUS_INTERVAL_S) continue;
        last_status_time      = now;
        uint64_t frames       = st.tx.total_frames_tx;
        uint64_t errs         = st.tx.total_send_errors;
        uint64_t parity_count = st.tx.total_fec_parity_tx;
        (void)last_status_frames;
        last_status_frames = frames;
        if (cfg->verbose) {
            fprintf(stderr, "\rTX: %llu frames, %llu sends with errors, FEC parity %llu, peak %d          \n",
                    (unsigned long long)frames, (unsigned long long)errs, (unsigned long long)parity_count,
                    (int)st.peak_level);
        } else {
            fprintf(stderr, "\rTX: %llu frames, %llu sends with errors, FEC parity %llu          \n",
                    (unsigned long long)frames, (unsigned long long)errs, (unsigned long long)parity_count);
        }
#ifdef ULLLAS_TEST_BACKEND
        {
            const char *jsonl = getenv("ULLLAS_TEST_STATS_JSONL");
            if (jsonl && *jsonl) {
                char line[512];
                snprintf(line, sizeof(line),
                         "{\"role\":\"sender\",\"t\":%.3f,\"frames_tx\":%llu,\"packets_tx\":%llu,"
                         "\"send_errors\":%llu,\"fec_parity_tx\":%llu}",
                         difftime(now, suite_start_time), (unsigned long long)frames,
                         (unsigned long long)st.tx.total_packets_tx, (unsigned long long)errs,
                         (unsigned long long)parity_count);
                test_stats_append(jsonl, line);
            }
        }
#endif
    }

#ifdef ULLLAS_TEST_BACKEND
    {
        const char *stats_path = getenv("ULLLAS_TEST_STATS");
        if (stats_path && *stats_path) {
            char json[512];
            snprintf(json, sizeof(json),
                     "{\"role\":\"sender\",\"channels\":%d,\"sample_rate\":%d,\"bit_depth\":%u,\"buffer\":%d,"
                     "\"fec\":%d,\"frames_tx\":%llu,\"packets_tx\":%llu,\"send_errors\":%llu,"
                     "\"fec_parity_tx\":%llu}",
                     st.channels, st.sample_rate, cfg->bit_depth, st.buffer_size, fec,
                     (unsigned long long)st.tx.total_frames_tx, (unsigned long long)st.tx.total_packets_tx,
                     (unsigned long long)st.tx.total_send_errors, (unsigned long long)st.tx.total_fec_parity_tx);
            test_stats_write(stats_path, json);
        }
    }
#endif

    fprintf(stderr, "\nShutting down sender...\n");
    st.audio->vtable->stop(st.audio);
    st.audio->vtable->destroy(st.audio);
    free(st.audio);
    udp_sender_destroy(&st.tx);
    return 0;
}

/* ----------------------------------------------------------------------
 *  Receiver main
 * ---------------------------------------------------------------------- */

static int run_receiver(Config *cfg) {
    ReceiverState st;
    memset(&st, 0, sizeof(st));
    st.cfg                = cfg;
    st.channels           = cfg->out_channel_count;
    st.buffer_size        = (int)cfg->buffer_size;
    st.bit_depth          = (int)cfg->bit_depth;
    st.fec_enabled        = cfg->fec_group_size > 0 ? 1 : 0;
    st.drift_comp_enabled = cfg->drift_comp ? 1 : 0;
    st.started            = 0;

    if (rb_init(&st.rb, RX_RB_FRAMES, st.channels) != 0) {
        fprintf(stderr, "Failed to init ring buffer\n");
        return -1;
    }

    st.audio = create_audio_backend(cfg);
    if (!st.audio) {
        rb_destroy(&st.rb);
        return -1;
    }

    if (st.audio->vtable->init(st.audio, cfg->device_name, cfg->sample_rate, 0, st.channels,
                                NULL, cfg->out_channel_map, (int)cfg->buffer_size,
                                receiver_callback, &st) != 0) {
        fprintf(stderr, "Failed to init audio\n");
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        rb_destroy(&st.rb);
        return -1;
    }

    st.buffer_size = st.audio->buffer_size;
    st.sample_rate = (int)st.audio->sample_rate;
    if ((unsigned int)st.buffer_size != cfg->buffer_size) {
        fprintf(stderr, "Warning: requested buffer size %u, driver uses %d\n", cfg->buffer_size, st.buffer_size);
    }
    if ((unsigned int)st.sample_rate != cfg->sample_rate) {
        fprintf(stderr, "Warning: requested sample rate %u, driver uses %d\n", cfg->sample_rate, st.sample_rate);
    }

    /* FEC releases a whole group at once and hides N+1 packets of delay.
     * The ring must be primed for at least one full group or the audio
     * callback underruns every time a group boundary lands unfavourably. */
    {
        unsigned int effective_jitter = cfg->jitter_packets;
        if (cfg->fec_group_size > 0 && effective_jitter < cfg->fec_group_size + 1) {
            effective_jitter = cfg->fec_group_size + 1;
        }
        st.jitter_target_frames = (int)effective_jitter * st.buffer_size;
        /* The SRC filter history is tiny (~0.3 ms) and lives inside the
         * configured jitter delay; it must not add another full packet of
         * playback latency.  Only tiny buffer sizes need a floor so the
         * resampler always has its TAPS history available. */
        if (cfg->drift_comp && st.jitter_target_frames < DRIFT_SRC_TAPS + 2) {
            st.jitter_target_frames = DRIFT_SRC_TAPS + 2;
        }
    }
    /* The SRC only keeps its filter history between callbacks; each callback
     * tops the FIFO up to the exact amount needed for the next output block. */
    st.src_target_frames = (size_t)DRIFT_SRC_TAPS + 2u;
    st.reorder_timeout_s = 0.015;

    if (cfg->jitter_packets < 2) {
        fprintf(stderr,
                "Warning: --jitter %u is too low for unsynced clocks. "
                "Use --jitter 2 or higher.\n",
                cfg->jitter_packets);
    }
    if (!cfg->drift_comp) {
        fprintf(stderr,
                "Note: --drift-comp is off. If sender and receiver use independent "
                "clocks, audio may drift and glitch over time. Consider adding "
                "--drift-comp as a safeguard.\n");
    }

    int max_per_pkt = udp_compute_max_samples_per_packet(st.channels, st.bit_depth);
    if (max_per_pkt <= 0) {
        fprintf(stderr, "Bad channels/bit_depth combination\n");
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        rb_destroy(&st.rb);
        return -1;
    }

    /* Use a generous unpack scratch that fits any single MTU-sized
     * packet plus a comfort margin. */
    st.unpack_scratch_frames = (size_t)max_per_pkt;
    if (st.unpack_scratch_frames < (size_t)st.buffer_size) {
        st.unpack_scratch_frames = (size_t)st.buffer_size;
    }
    st.unpack_scratch = (int32_t *)calloc(st.unpack_scratch_frames * (size_t)st.channels, sizeof(int32_t));
    if (!st.unpack_scratch) {
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        rb_destroy(&st.rb);
        return -1;
    }
    st.pending_stride = (size_t)max_per_pkt * (size_t)st.channels * (size_t)pcm_bytes_per_sample(st.bit_depth);
    if (st.pending_stride < 64) st.pending_stride = 64;
    st.pending_payload = (uint8_t *)calloc((size_t)RX_REORDER_SLOTS * st.pending_stride, 1);
    if (!st.pending_payload) {
        fprintf(stderr, "Failed to allocate reorder buffer\n");
        free(st.unpack_scratch);
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        rb_destroy(&st.rb);
        return -1;
    }

    plc_init(&st.plc, st.channels, (unsigned)st.sample_rate, cfg->plc ? 1 : 0);
    rate_reset(&st.tx_rate);
    rate_reset(&st.rx_rate);

    if (st.drift_comp_enabled) {
        /* The SRC input staging buffer and internal FIFO must hold a full
         * receiver block even at the most extreme supported ratio.  A fixed
         * 1024-frame staging buffer starved 2048-frame blocks every callback. */
        double max_step = 1.0 / (1.0 - DRIFT_MAX_RATIO_DEV);
        size_t max_input = (size_t)ceil((double)st.buffer_size * max_step) +
                           (size_t)DRIFT_SRC_TAPS + 64u;
        st.src_buf_frames = max_input < 1024u ? 1024u : max_input;
        drift_src_init_capacity(&st.src, st.channels, max_input + 256u);
        st.src_ratio          = 1.0;
        st.buf_smooth         = (double)st.jitter_target_frames + (double)st.buffer_size;
        st.feed_smooth        = 1.0;
        st.drift_ctrl_init    = 0;
        st.drift_feed_ready   = 0;
        st.src_buf = (int32_t *)calloc(st.src_buf_frames * (size_t)st.channels, sizeof(int32_t));
        if (!st.src_buf || !st.src.buf) {
            fprintf(stderr, "Failed to allocate drift SRC buffer\n");
            free(st.src_buf);
            free(st.unpack_scratch);
            free(st.pending_payload);
            st.audio->vtable->destroy(st.audio);
            free(st.audio);
            rb_destroy(&st.rb);
            return -1;
        }
    } else {
        st.src_buf   = NULL;
    }

    if (st.fec_enabled) {
        size_t payload_size = expected_payload_bytes(st.channels, st.bit_depth, st.buffer_size);
        if (fec_rx_init(&st.fec, (int)cfg->fec_group_size, payload_size) != 0) {
            fprintf(stderr, "Failed to init FEC receiver\n");
            free(st.unpack_scratch);
            free(st.pending_payload);
            st.audio->vtable->destroy(st.audio);
            free(st.audio);
            rb_destroy(&st.rb);
            return -1;
        }
    }

    const char *mcast = (cfg->use_multicast && cfg->target_addr[0] != '\0') ? cfg->target_addr : NULL;
    if (udp_receiver_init(&st.rx, cfg->bind_addr, cfg->port, mcast, cfg->iface_addr, cfg->use_multicast,
                          st.sample_rate, st.channels, st.bit_depth, max_per_pkt) != 0) {
        fprintf(stderr, "Failed to init network receiver\n");
        free(st.unpack_scratch);
        free(st.pending_payload);
        if (st.fec_enabled) fec_rx_destroy(&st.fec);
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        rb_destroy(&st.rb);
        return -1;
    }

    rt_lock_memory();

#ifdef ULLLAS_TEST_BACKEND
    {
        const char *tp = getenv("ULLLAS_TEST_TELEMETRY");
        if (tp && *tp) {
            st.telemetry = fopen(tp, "w");
            if (st.telemetry) setvbuf(st.telemetry, NULL, _IOFBF, 1 << 20);
            st.telemetry_start = test_backend_now_seconds();
        }
    }
#endif

    if (st.audio->vtable->start(st.audio) != 0) {
        fprintf(stderr, "Failed to start audio\n");
        free(st.unpack_scratch);
        free(st.pending_payload);
        if (st.fec_enabled) fec_rx_destroy(&st.fec);
        udp_receiver_destroy(&st.rx);
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        rb_destroy(&st.rb);
        return -1;
    }
#ifdef ULLLAS_TEST_BACKEND
    test_mark_ready();
#endif

    fprintf(stderr,
            "ULLLAS receiver: %d ch @ %u Hz, %u-bit, buffer %u, jitter %u pkts (%d frames)%s%s%s -> port %u\n",
            st.channels, (unsigned)st.sample_rate, cfg->bit_depth, (unsigned)st.buffer_size, cfg->jitter_packets,
            st.jitter_target_frames, cfg->plc ? " [PLC]" : "", cfg->fec_group_size > 0 ? " [FEC]" : "",
            cfg->drift_comp ? " [drift-comp]" : "", cfg->port);
    if (cfg->drift_comp) {
        fprintf(stderr, "Drift target: %d frames\n", st.jitter_target_frames);
    }
#ifdef _WIN32
    fprintf(stderr, "IMPORTANT: Click the ASIO4ALL tray icon and enable your speaker/headphone output!\n");
#endif
    fprintf(stderr, "Waiting for stream (need %d frames to start)...\n",
            st.jitter_target_frames + st.buffer_size);

    /* This thread does the receive loop. Raise its priority - the audio
     * callback already runs at driver RT priority. */
    rt_raise_thread_priority();

    time_t last_status          = time(NULL);
    time_t suite_start_time     = last_status;
    (void)suite_start_time;
    st.buf_min = (size_t)-1;
    while (app_should_run()) {
        PcmHeader      hdr;
        const uint8_t *payload     = NULL;
        size_t         payload_len = 0;
        int            r           = udp_receiver_recv(&st.rx, &hdr, &payload, &payload_len);
        if (r < 0) {
            break;
        }
        if (r > 0) {
            if (st.drift_comp_enabled)
                rate_add(&st.tx_rate, hdr.timestamp, mono_seconds(), (double)st.sample_rate);
            if (st.fec_enabled) {
                if (hdr.flags & PCM_FLAG_PARITY) {
                    st.fec_parity_rx++;
                } else {
                    st.fec_data_rx++;
                }
                fec_rx_process(&st.fec, hdr.seq, (hdr.flags & PCM_FLAG_PARITY) ? 1 : 0, hdr.num_samples, payload,
                               payload_len, rx_emit_packet, &st);
            } else if ((hdr.flags & PCM_FLAG_PARITY) == 0) {
                rx_handle_nonfec_packet(&st, hdr.seq, hdr.num_samples, hdr.timestamp, payload, payload_len,
                                        mono_seconds());
            }
        } else if (!st.fec_enabled) {
            /* Idle timeout tick: expire any pending out-of-order gap even if
             * no new packet arrives right now. */
            rx_pending_release(&st, mono_seconds(), 0);
        }

        time_t now = time(NULL);
        if (now - last_status >= STATUS_INTERVAL_S) {
            last_status        = now;
            uint64_t recovered = st.total_recovered;
            uint64_t lost      = st.total_packets_lost;

            if (st.buf_display < 1.0)
                st.buf_display = (double)(st.buf_min + st.buf_max) * 0.5;
            else
                st.buf_display = st.buf_display * 0.7 + (double)(st.buf_min + st.buf_max) * 0.15;
            unsigned buf_disp = (unsigned)(st.buf_display + 0.5);
            unsigned buf_lo   = (unsigned)st.buf_min;
            unsigned buf_hi   = (unsigned)st.buf_max;

            st.buf_min = (size_t)-1;
            st.buf_max = 0;

            if (cfg->verbose) {
                fprintf(stderr,
                        "\rRX: %llu pkts, lost %llu, recovered %llu, dups %llu, reord %llu, drift-ratio %.6f, "
                        "underrun %d, srcstarve %llu, buf %u (%u-%u) frames, peak %d          \n",
                        (unsigned long long)st.total_packets_rx, (unsigned long long)lost,
                        (unsigned long long)recovered, (unsigned long long)st.total_dups,
                        (unsigned long long)st.total_reorders, st.src_ratio,
                        st.underruns, (unsigned long long)st.src_starved, buf_disp, buf_lo, buf_hi, (int)st.peak_level);
            } else {
                fprintf(stderr,
                        "\rRX: %llu pkts, lost %llu, recovered %llu, underrun %d, srcstarve %llu, buf %u (%u-%u) "
                        "frames          \n",
                        (unsigned long long)st.total_packets_rx, (unsigned long long)lost,
                        (unsigned long long)recovered, st.underruns, (unsigned long long)st.src_starved, buf_disp,
                        buf_lo, buf_hi);
            }
#ifdef ULLLAS_TEST_BACKEND
            {
                const char *jsonl = getenv("ULLLAS_TEST_STATS_JSONL");
                if (jsonl && *jsonl) {
                    char line[640];
                    snprintf(line, sizeof(line),
                             "{\"role\":\"receiver\",\"t\":%.3f,\"packets_rx\":%llu,\"lost\":%llu,"
                             "\"recovered\":%llu,\"dups\":%llu,\"reorders\":%llu,\"underruns\":%d,"
                             "\"src_starved\":%llu,\"buf_disp\":%u,\"buf_min\":%u,\"buf_max\":%u}",
                             difftime(now, suite_start_time), (unsigned long long)st.total_packets_rx,
                             (unsigned long long)lost, (unsigned long long)recovered,
                             (unsigned long long)st.total_dups, (unsigned long long)st.total_reorders,
                             st.underruns, (unsigned long long)st.src_starved, buf_disp, buf_lo, buf_hi);
                    test_stats_append(jsonl, line);
                }
            }
#endif
        }
    }

    fprintf(stderr, "\nShutting down receiver...\n");
    if (st.fec_enabled) {
        fec_rx_flush(&st.fec, rx_emit_packet, &st);
    }

#ifdef ULLLAS_TEST_BACKEND
    {
        const char *stats_path = getenv("ULLLAS_TEST_STATS");
        if (stats_path && *stats_path) {
            char json[768];
            unsigned long long buf_lo = st.buf_min == (size_t)-1 ? 0 : (unsigned long long)st.buf_min;
            snprintf(json, sizeof(json),
                     "{\"role\":\"receiver\",\"channels\":%d,\"sample_rate\":%d,\"bit_depth\":%d,\"buffer\":%d,"
                     "\"jitter\":%u,\"plc\":%d,\"fec\":%u,\"drift_comp\":%d,\"packets_rx\":%llu,"
                     "\"packets_lost\":%llu,\"dups\":%llu,\"reorders\":%llu,\"recovered\":%llu,"
                     "\"underruns\":%d,\"src_starved\":%llu,\"frames_rx\":%llu,\"fec_data_rx\":%llu,"
                     "\"fec_parity_rx\":%llu,\"buf_min\":%llu,\"buf_max\":%llu}",
                     st.channels, st.sample_rate, st.bit_depth, st.buffer_size, cfg->jitter_packets,
                     cfg->plc ? 1 : 0, cfg->fec_group_size, cfg->drift_comp ? 1 : 0,
                     (unsigned long long)st.total_packets_rx, (unsigned long long)st.total_packets_lost,
                     (unsigned long long)st.total_dups, (unsigned long long)st.total_reorders,
                     (unsigned long long)st.total_recovered, st.underruns, (unsigned long long)st.src_starved,
                     (unsigned long long)st.total_frames_rx, (unsigned long long)st.fec_data_rx,
                     (unsigned long long)st.fec_parity_rx, buf_lo, (unsigned long long)st.buf_max);
            test_stats_write(stats_path, json);
        }
    }
#endif

    if (st.fec_enabled) {
        fec_rx_destroy(&st.fec);
    }
    st.audio->vtable->stop(st.audio);
#ifdef ULLLAS_TEST_BACKEND
    if (st.telemetry) {
        fflush(st.telemetry);
        fclose(st.telemetry);
        st.telemetry = NULL;
    }
#endif
    st.audio->vtable->destroy(st.audio);
    free(st.audio);
    udp_receiver_destroy(&st.rx);
    free(st.unpack_scratch);
    free(st.pending_payload);
    free(st.src_buf);
    drift_src_destroy(&st.src);
    rb_destroy(&st.rb);
    return 0;
}

int main(int argc, char **argv) {
    Config cfg;
    if (config_parse(&cfg, argc, argv) != 0) {
        return 1;
    }

#ifdef _WIN32
    SetConsoleCtrlHandler(ctrl_handler, TRUE);
#else
    signal(SIGINT, sig_handler);
    signal(SIGTERM, sig_handler);
#endif

    if (cfg.list_devices) {
        AudioBackend *ab = create_audio_backend(&cfg);
        if (ab) {
            ab->vtable->list_devices(ab);
            free(ab);
            return 0;
        }
        fprintf(stderr, "No backend available to list devices\n");
        return 1;
    }

    if (cfg.is_sender) {
        return run_sender(&cfg);
    }
    return run_receiver(&cfg);
}
