#include "audio.h"
#include "config.h"
#include "network.h"
#include "pcm_proto.h"
#include "plc.h"
#include "fec.h"
#include "ringbuffer.h"
#include "rt_thread.h"
#include "drift_src.h"
#include "rate_est.h"
#include "rx_seq.h"
#include "burst_est.h"
#include "atomics.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <winsock2.h>
#define sleep_ms(ms) Sleep(ms)
static volatile LONG g_running  = 1;
static volatile LONG g_finished = 0;
static BOOL WINAPI   ctrl_handler(DWORD type) {
    InterlockedExchange(&g_running, 0);
    if (type != CTRL_C_EVENT && type != CTRL_BREAK_EVENT) {
        /* Closing the console, logoff, shutdown: Windows kills the process as
         * soon as this handler returns.  Give main() time to stop the ASIO
         * driver first (the system itself allows about 5 s). */
        for (int i = 0; i < 90 && !InterlockedExchangeAdd(&g_finished, 0); i++) Sleep(50);
    }
    return TRUE;
}
static int g_running_load(void) {
    return (int)InterlockedExchangeAdd(&g_running, 0);
}
/* Wait on the main thread.  It owns the window the ASIO backend hands to the
 * driver, so it has to process messages: otherwise the driver's own messages
 * are never delivered and every program that broadcasts one hangs. */
static void main_sleep_ms(DWORD ms) {
    DWORD start = GetTickCount(), waited = 0;
    while (waited < ms) {
        MSG msg;
        MsgWaitForMultipleObjects(0, NULL, FALSE, ms - waited, QS_ALLINPUT);
        while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) DispatchMessageA(&msg);
        waited = GetTickCount() - start;
    }
}
#else
#include <unistd.h>
#include <signal.h>
#include <time.h>
#define sleep_ms(ms) usleep((ms) * 1000)
#define main_sleep_ms(ms) sleep_ms(ms)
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
#ifdef ULLLAS_TEST_VIRTUAL_TIME
    return test_virtual_seconds(); /* tests/stream_tests.c */
#elif defined(_WIN32)
    static LARGE_INTEGER freq; /* set by the first call in main(), before any thread exists */
    LARGE_INTEGER        c;
    if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)freq.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
#endif
}

/* Drift-control loop constants (all time constants in seconds, independent
 * of sample rate and buffer size).  The deadband is expressed as a fraction
 * of one sender block: asynchronous SRC consumption versus packet-quantised
 * arrival hatches a natural one-block sawtooth in FIFO fill that must not be
 * mistaken for clock drift. */
#define DRIFT_BUF_TAU_S             1.00
#define DRIFT_FEED_TAU_S            0.25
#define DRIFT_LAG_TAU_S             2.00
#define DRIFT_FEED_MAX_UNC_PPM      60.0
#define DRIFT_P_TAU_S               3.00
/* Bound the trim towards the target so escaping a low-fill startup state or
 * draining excess latency stays below one cent of pitch; feed-forward still
 * tracks real drift. */
#define DRIFT_P_MAX                 0.0005
#define DRIFT_RATIO_TAU_S           0.15
#define DRIFT_MAX_RATIO_DEV         0.02
#define DRIFT_RATIO_SLEW_PER_S      0.01
/* Clocks this close count as identical, which keeps a synchronised pair
 * bit-exact.  Any real error snapped to zero is left to the trim, and that only
 * reacts once the level is off by a good part of a block. */
#define DRIFT_FEED_SNAP             5e-6
#define DRIFT_BUF_DEADBAND_FRAC     0.80
#define DRIFT_BUF_TOLERANCE_FRAC    0.10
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
/* With no stream for this long, renew the multicast membership: the join may
 * have failed (network not up yet) or have been forgotten by the switch. */
#define RX_REJOIN_INTERVAL_S 3.0
/* Consecutive socket errors (10 ms apart) before the receiver is rebuilt. */
#define RX_MAX_SOCKET_ERRORS 100

/* Latency trim: outages, bursts and drifting clocks can leave more audio
 * buffered than configured.  If the average level over this window is too
 * high, the surplus is skipped.  There is deliberately no exception for links
 * that could use the extra cushion: how much to buffer is decided by --jitter,
 * not by the program. */
#define TRIM_WINDOW_S 1.0
/* Twice the surplus that is skipped anyway (our device dropped out for a moment)
 * is clear a little sooner.  Not at once: it often bridges the next dropout. */
#define TRIM_BACKLOG_S 0.7

/* run_sender()/run_receiver(): the stream must be rebuilt. */
#define RUN_RESTART 1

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

/* |v| without the INT32_MIN overflow, which hid negative full scale. */
static inline int32_t abs_sample(int32_t v) {
    if (v >= 0) return v;
    return v == INT32_MIN ? INT32_MAX : -v;
}

static int32_t compute_peak_planar(const int32_t *const *bufs, int channels, int samples) {
    int32_t peak = 0;
    for (int ch = 0; ch < channels; ch++) {
        for (int i = 0; i < samples; i++) {
            int32_t v = abs_sample(bufs[ch][i]);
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

#ifdef ULLLAS_TEST_BACKEND
#define TELEMETRY_ROWS 65536u /* far more than the callbacks between two writes */
typedef struct {
    double   t, abs, ratio, tx_rate, rx_rate, tx_unc, rx_unc, since;
    uint64_t frame, src_starved, skipped;
    size_t   avail, fifo;
    int      nframes, target, started, underruns;
    unsigned tx_burst, rx_burst;
} TelemetryRow;
#endif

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

    /* Playback is running (not priming). Written by the audio callback, read
     * by the network thread. */
    int started;

    /* Network thread. */
    RtThread net_thread;
    int      net_stop;
    int      net_failed;
    RxSeq    seq;
    int      fec_active;             /* current stream uses our FEC layout */
    int      fec_foreign;            /* sender's differing FEC setting + 1 */
    uint64_t last_emitted_timestamp; /* sender frame counter at end of last payload */
    int      have_last_timestamp;
    uint32_t parity_gap;             /* packets found missing by a parity packet we do not use */
    BurstEst tx_burst;
    int      tx_burst_frames; /* published to the audio callback */
    uint64_t tx_arrival;      /* time of the last data packet (bits of a double), likewise */
    double   last_arrival;
    double   write_lag;         /* mean of (jitter-free - actual) write position, frames */
    double   write_lag_s;       /* time averaged so far */
    const PcmHeader *fec_input; /* packet being fed to the FEC window */

    int drift_comp_enabled;

    /* Latency trim (audio callback). */
    double   trim_sum;   /* of the level at each callback in the window */
    uint64_t trim_count;
    BurstEst rx_burst;
    int32_t *fade_buf; /* 2 * src_buf_frames interleaved frames */

    /* Drift compensation via sample-rate conversion. */
    DriftSrc        src;
    volatile double src_ratio;
    RateEstimator   tx_rate;     /* network thread */
    uint64_t        tx_clock_seq, tx_clock_pub[4];
    struct {
        double rate, unc_ppm, t, pos;
    } tx_clock;                  /* audio callback's copy, see tx_clock_publish() */
    RateEstimator   rx_rate;     /* audio callback */
    uint64_t        audio_frames;
    double          drift_level; /* total buffered audio as seen by the last control step */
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
    uint64_t total_skipped; /* surplus frames dropped, for the test telemetry */
    int32_t  peak_level;

    double buf_display;
    size_t buf_min;
    size_t buf_max;

#ifdef ULLLAS_TEST_BACKEND
    /* High-rate buffer/pitch telemetry: filled by the audio callback, written
     * to the file by the main thread. */
    FILE         *telemetry;
    TelemetryRow *telemetry_rows;
    uint64_t      telemetry_in, telemetry_out;
    double        telemetry_start;
    uint64_t      telemetry_frames;
#endif
} ReceiverState;

#ifdef ULLLAS_TEST_BACKEND
static void telemetry_write(ReceiverState *st) {
    if (!st->telemetry) return;
    uint64_t in = ATOMIC_LOAD_ACQ(&st->telemetry_in), out = st->telemetry_out;
    for (; out != in; out++) {
        const TelemetryRow *r = &st->telemetry_rows[out % TELEMETRY_ROWS];
        fprintf(st->telemetry,
                "{\"t\":%.6f,\"abs\":%.6f,\"frame\":%llu,\"nframes\":%d,\"avail\":%zu,\"fifo\":%zu,"
                "\"total\":%zu,\"target\":%d,\"started\":%d,\"drift\":%d,\"ratio\":%.9f,"
                "\"tx_rate\":%.9f,\"rx_rate\":%.9f,\"tx_unc\":%.3f,\"rx_unc\":%.3f,"
                "\"underruns\":%d,\"src_starved\":%llu,\"tx_burst\":%u,\"rx_burst\":%u,\"skipped\":%llu,\"since\":%.1f}\n",
                r->t, r->abs, (unsigned long long)r->frame, r->nframes, r->avail, r->fifo, r->avail + r->fifo,
                r->target, r->started, st->drift_comp_enabled, r->ratio, r->tx_rate, r->rx_rate, r->tx_unc, r->rx_unc,
                r->underruns, (unsigned long long)r->src_starved, r->tx_burst, r->rx_burst,
                (unsigned long long)r->skipped, r->since);
    }
    fflush(st->telemetry);
    ATOMIC_STORE_REL(&st->telemetry_out, out);
}
#endif

static int32_t compute_peak_interleaved(const int32_t *interleaved, int channels, int frames) {
    int32_t peak  = 0;
    size_t  total = (size_t)channels * (size_t)frames;
    for (size_t i = 0; i < total; i++) {
        int32_t v = abs_sample(interleaved[i]);
        if (v > peak) peak = v;
    }
    return peak;
}

/* Average how far the buffer's write position trails the fitted sender clock.
 * It stands still between arrivals, so over one interval the mean distance is
 * the one at its midpoint.  This covers everything that lowers the average
 * level: sender block size, network jitter, waiting for FEC recovery. */
static void tx_track_lag(ReceiverState *st, double now) {
    double dt = now - st->last_arrival;
    if (st->have_last_timestamp && st->tx_rate.valid && dt > 0.0 && dt < RX_SEQ_TIMEOUT_S) {
        double ideal = rate_position(&st->tx_rate, now - 0.5 * dt, (double)st->sample_rate);
        if (st->write_lag_s < DRIFT_LAG_TAU_S) st->write_lag_s += dt;
        st->write_lag += dt / st->write_lag_s * (ideal - (double)st->last_emitted_timestamp - st->write_lag);
    }
    st->last_arrival = now;
}

/* Publish the sender clock estimate to the audio callback (seqlock: the
 * callback never waits, it just keeps its previous copy on a collision).
 * The position is the average write position in ring-buffer frames. */
static void tx_clock_publish(ReceiverState *st) {
    const RateEstimator *e = &st->tx_rate;
    double   v[4]  = {e->rate, e->valid ? e->slope_unc_ppm : -1.0, e->fit_t,
                      e->fit_f - st->write_lag +
                          (double)(int64_t)(st->rb.write_frames - st->last_emitted_timestamp)};
    uint64_t count = st->tx_clock_seq;
    ATOMIC_STORE_REL(&st->tx_clock_seq, count + 1u);
    ATOMIC_FENCE();
    for (int i = 0; i < 4; i++) {
        uint64_t u;
        memcpy(&u, &v[i], sizeof(u));
        ATOMIC_STORE_REL(&st->tx_clock_pub[i], u);
    }
    ATOMIC_STORE_REL(&st->tx_clock_seq, count + 2u);
}

static void tx_clock_read(ReceiverState *st) {
    uint64_t count = ATOMIC_LOAD_ACQ(&st->tx_clock_seq);
    uint64_t u[4];
    if (count & 1u) return;
    for (int i = 0; i < 4; i++) u[i] = ATOMIC_LOAD_ACQ(&st->tx_clock_pub[i]);
    ATOMIC_FENCE();
    if (ATOMIC_LOAD_ACQ(&st->tx_clock_seq) == count) memcpy(&st->tx_clock, u, sizeof(st->tx_clock));
}

static void rx_reset_trim(ReceiverState *st) {
    st->trim_sum   = 0.0;
    st->trim_count = 0;
}

static size_t common_divisor(size_t a, size_t b) {
    while (b > 0) {
        size_t rest = a % b;
        a           = b;
        b           = rest;
    }
    return a;
}

/* Peak-to-peak movement of the level as the callbacks see it: arrivals of
 * tx_burst frames against callbacks taking rx_burst leave all but their common
 * divisor, and within a burst of callbacks the level falls block by block. */
static size_t rx_level_swing(size_t tx_burst, size_t rx_burst, size_t nframes) {
    return (tx_burst > 0 ? tx_burst - common_divisor(tx_burst, rx_burst) : 0) +
           (rx_burst > nframes ? rx_burst - nframes : 0);
}

/* The level right now that amounts to an average of `want`: the time since the
 * last arrival tells how far the level has come down from its peak. */
static size_t rx_level_now(ReceiverState *st, size_t want, size_t tx_burst, size_t nframes, double now) {
    uint64_t bits = ATOMIC_LOAD_ACQ(&st->tx_arrival);
    double   arrival;
    memcpy(&arrival, &bits, sizeof(arrival));
    size_t step  = common_divisor(tx_burst, nframes);
    size_t swing = tx_burst - step;
    double since = fmax(0.0, (now - arrival) * (double)st->sample_rate);
    size_t down  = since < (double)swing ? (size_t)since / step * step : swing;
    return want + swing / 2 - down;
}

/* A surplus of this size is skipped.  Skipping is audible, so tolerate less than
 * one step in which the level moves (or 2 ms with tiny blocks).  Drift
 * compensation removes a surplus inaudibly and only needs help with a large
 * one; beyond some 5 ms more it would have to bend the pitch too far. */
static size_t rx_trim_limit(const ReceiverState *st, size_t step) {
    size_t limit = (size_t)st->sample_rate / 500u;
    if (limit < step) limit = step;
    size_t more = (size_t)st->sample_rate / 187u; /* 256 frames at 48 kHz */
    if (more > limit) more = limit;
    return st->drift_comp_enabled ? limit + more : limit;
}

/* Returns how many frames to skip because the average level is at least `limit`
 * above `want`. */
static size_t rx_surplus_frames(ReceiverState *st, size_t level, size_t want, size_t swing, size_t limit,
                                size_t nframes) {
    st->trim_sum += (double)level;
    st->trim_count++;
    double average = st->trim_sum / (double)st->trim_count;
    double seconds = (double)st->trim_count * (double)nframes / (double)st->sample_rate;
    int    backlog = seconds >= TRIM_BACKLOG_S && average >= (double)(want + 2 * limit);
    if (seconds < TRIM_WINDOW_S && !backlog) return 0;
    rx_reset_trim(st);
    if (average < (double)(want + limit)) return 0;

    /* The surplus may be gone again by now: never cut into the cushion. */
    size_t surplus = (size_t)(average - (double)want);
    size_t trough  = want - swing / 2;
    size_t above   = level > trough ? level - trough : 0;
    if (surplus > above) surplus = above;
    return 2 * surplus >= limit ? surplus : 0;
}

/* Read n <= src_buf_frames interleaved frames; with *skip > 0, cross-fade from
 * the current position to the audio *skip frames later.  *skip is cleared if
 * there is not enough audio for that. */
static size_t rx_read_ring(ReceiverState *st, int32_t *dst, size_t n, size_t *skip) {
    if (*skip > 0 && n + *skip > rb_available_read_frames(&st->rb)) *skip = 0;
    if (*skip == 0) return rb_read_interleaved(&st->rb, dst, n);

    const int32_t *current = st->fade_buf, *later;
    if (*skip < n) { /* both parts overlap */
        rb_read_interleaved(&st->rb, st->fade_buf, n + *skip);
        later = st->fade_buf + *skip * (size_t)st->channels;
    } else {
        int32_t *second = st->fade_buf + st->src_buf_frames * (size_t)st->channels;
        rb_read_interleaved(&st->rb, st->fade_buf, n);
        rb_skip(&st->rb, *skip - n);
        rb_read_interleaved(&st->rb, second, n);
        later = second;
    }
    /* dst may be fade_buf itself: `later` is always ahead of what is written. */
    for (size_t i = 0; i < n; i++) {
        double g = (double)(i + 1) / (double)(n + 1);
        for (int ch = 0; ch < st->channels; ch++) {
            size_t k = i * (size_t)st->channels + (size_t)ch;
            dst[k]   = (int32_t)((double)current[k] + g * ((double)later[k] - (double)current[k]));
        }
    }
    return n;
}

/* One output block of at most buffer_size frames. */
static void receiver_block(ReceiverState *st, int32_t *const *outputs, int nframes) {
    double now = mono_seconds();

    /* Stream discontinuity signalled by the network thread. */
    if (rb_apply_reset(&st->rb)) {
        ATOMIC_STORE_INT(&st->started, 0);
        rx_reset_trim(st);
        if (st->drift_comp_enabled) {
            drift_src_reset(&st->src);
            st->src_ratio        = 1.0;
            st->feed_smooth      = 1.0;
            st->drift_center_i   = 0.0;
            st->drift_ctrl_init  = 0;
            st->drift_feed_ready = 0;
        }
    }

    size_t avail = rb_available_read_frames(&st->rb);

    /* Peak-to-peak size of the sawtooth in the buffer level caused by a
     * sender with larger blocks and/or a driver running callbacks in bursts.
     * Up to the configured jitter target the cushion absorbs it. */
    size_t tx_burst = (size_t)ATOMIC_LOAD_INT(&st->tx_burst_frames);
    size_t rx_burst = burst_add(&st->rx_burst, (uint32_t)nframes, now, (double)st->sample_rate);
    size_t rx_extra      = rx_burst > (size_t)nframes ? rx_burst - (size_t)nframes : 0;
    size_t target_frames = (size_t)st->jitter_target_frames;
    size_t sawtooth      = (tx_burst > (size_t)nframes ? tx_burst - (size_t)nframes : 0) + rx_extra;
    /* Average level before this callback takes its block.  Aiming at the
     * pre-consume level keeps the retained delay at exactly the jitter target
     * instead of an accidental extra packet.  With a sawtooth larger than the
     * target the average has to be higher, or every trough would underrun;
     * half of the configured cushion is then left at the trough. */
    size_t want_level = target_frames + (size_t)nframes;
    if (sawtooth > target_frames) want_level += (sawtooth - target_frames) / 2;

    st->audio_frames += (uint64_t)nframes;
    if (st->drift_comp_enabled) {
        double rx_ts = now;
#ifdef ULLLAS_TEST_BACKEND
        rx_ts = test_backend_rx_timestamp(rx_ts);
#endif
        rate_add(&st->rx_rate, st->audio_frames, rx_ts, (double)st->sample_rate);
    }

#ifdef ULLLAS_TEST_BACKEND
    if (st->telemetry && st->telemetry_in - ATOMIC_LOAD_ACQ(&st->telemetry_out) < TELEMETRY_ROWS) {
        double   at = test_backend_now_seconds(), arrival;
        uint64_t bits = ATOMIC_LOAD_ACQ(&st->tx_arrival);
        memcpy(&arrival, &bits, sizeof(arrival));
        double since = bits ? (now - arrival) * (double)st->sample_rate : 0.0; /* frames since the last packet */
        TelemetryRow *row = &st->telemetry_rows[st->telemetry_in % TELEMETRY_ROWS];
        *row = (TelemetryRow){.t = at - st->telemetry_start, .abs = at, .frame = st->telemetry_frames,
                              .nframes = nframes, .avail = avail,
                              .fifo = st->drift_comp_enabled ? drift_src_avail(&st->src) : 0,
                              .target = st->jitter_target_frames, .started = st->started, .ratio = st->src_ratio,
                              .tx_rate = st->tx_rate.rate, .rx_rate = st->rx_rate.rate,
                              .tx_unc = st->tx_rate.slope_unc_ppm, .rx_unc = st->rx_rate.slope_unc_ppm,
                              .underruns = st->underruns, .src_starved = st->src_starved,
                              .tx_burst = (unsigned)tx_burst, .rx_burst = (unsigned)rx_burst,
                              .skipped = st->total_skipped, .since = since};
        ATOMIC_STORE_REL(&st->telemetry_in, st->telemetry_in + 1u);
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
         * configured jitter target, regardless of drift mode. */
        size_t start_frames = want_level + sawtooth / 2; /* the peak right after an arrival */
        if (avail >= start_frames) {
            /* Nothing is playing yet, so drop any surplus right here: later it
             * takes an audible skip or many seconds of drift trim.  A whole
             * block too much is a backlog (after a stall, everything held up
             * arrives at once); less is left over when the sender's blocks do
             * not match ours. */
            size_t keep = start_frames;
            if (avail < start_frames + (size_t)nframes) {
                keep = avail;
                if (rx_extra == 0 && tx_burst > 0) keep = rx_level_now(st, want_level, tx_burst, (size_t)nframes, now);
            }
            if (avail > keep) {
                size_t dropped = rb_skip(&st->rb, avail - keep);
                avail -= dropped;
                st->total_skipped += dropped;
            }
            rx_reset_trim(st);
            ATOMIC_STORE_INT(&st->started, 1);
        } else {
            for (int ch = 0; ch < st->channels; ch++) {
                memset(outputs[ch], 0, (size_t)nframes * sizeof(int32_t));
            }
            return;
        }
    }

    size_t fifo = st->drift_comp_enabled ? drift_src_avail(&st->src) : 0;
    size_t trim_limit = rx_trim_limit(st, tx_burst < (size_t)nframes ? tx_burst : (size_t)nframes);
    size_t skip = rx_surplus_frames(st, avail + fifo, want_level,
                                    rx_level_swing(tx_burst, rx_burst, (size_t)nframes), trim_limit, (size_t)nframes);

    if (st->drift_comp_enabled) {
        {
            const double max_dev  = DRIFT_MAX_RATIO_DEV;
            const double sample_rate = (double)st->sample_rate;
            double dt = (sample_rate > 0.0) ? ((double)nframes / sample_rate) : 0.0;

            double target = (double)want_level;
            /* The SRC FIFO is part of the total buffered audio.  Looking at
             * the ring alone makes the controller think the buffer is always
             * empty, so it keeps raising the ratio and bends the pitch. */
            double buffered = (double)avail + (double)fifo;

            tx_clock_read(st);
            int confident = st->tx_clock.unc_ppm >= 0.0 && st->tx_clock.unc_ppm < DRIFT_FEED_MAX_UNC_PPM &&
                            st->rx_rate.valid && st->rx_rate.slope_unc_ppm < DRIFT_FEED_MAX_UNC_PPM;
            int phase_free = 0;
            if (confident) {
                /* The level only changes in whole packets and depends on
                 * where the callback falls between two arrivals.  Replace it
                 * by its average over all phases: the average write position
                 * at the jitter-free time of this callback. */
                double late  = rate_position(&st->rx_rate, now, sample_rate) - (double)st->audio_frames;
                double write = st->tx_clock.pos + (now - st->tx_clock.t) * sample_rate * st->tx_clock.rate;
                double read  = (double)st->rb.read_frames - (double)fifo;
                double level = write - late - read + 0.5 * (double)rx_extra;
                /* Never trust it beyond what the packet grid can explain. */
                double range = (double)(tx_burst + rx_burst);
                phase_free   = fabs(level - buffered) <= range;
                if (phase_free) buffered = level;
            }

            if (!st->drift_ctrl_init) {
                /* Playback starts at the peak of the sawtooth. */
                st->buf_smooth      = phase_free ? buffered : buffered - 0.5 * (double)sawtooth;
                st->drift_ctrl_init = 1;
            }

            st->drift_level = buffered;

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
            if (confident) {
                double feed_raw = st->rx_rate.rate / st->tx_clock.rate;
                if (fabs(feed_raw - 1.0) < DRIFT_FEED_SNAP) feed_raw = 1.0;
                if (feed_raw >= 1.0 - max_dev &&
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
             * ratio (consume fewer input frames per output frame).  The trim
             * is weak within one sender block so it never chases the natural
             * one-block fractional-SRC versus packet-arrival sawtooth.
             * Beyond that it prevents underflow/overflow if the feed-forward
             * estimate lags a ramp or drifts.  The slow leaky integral below
             * removes any remaining DC centre offset. */
            double raw_err = target - st->buf_smooth;
            double block = (double)st->buffer_size;
            double kp = 1.0 / (sample_rate * DRIFT_P_TAU_S);
            double pterm;
            if (raw_err > 0.0) {
                /* Do not ignore a fill deficit: jitter=1 needs the full
                 * retained packet to ride out a packet-arrival boundary
                 * without extra buffering. */
                pterm = kp * raw_err;
                if (pterm > DRIFT_P_MAX) pterm = DRIFT_P_MAX;
            } else {
                /* Drain gently, and firmly once the excess is more than the
                 * packet sawtooth can explain.  From the trim limit on it is
                 * about to be skipped: bending the pitch further for that
                 * moment would be audible and gain nothing. */
                double firm = fmax(raw_err, -(double)trim_limit) + DRIFT_BUF_DEADBAND_FRAC * block;
                pterm = kp * (raw_err + DRIFT_BUF_TOLERANCE_FRAC * block);
                if (pterm < -DRIFT_P_MAX) pterm = -DRIFT_P_MAX;
                pterm = fmin(fmin(pterm, kp * firm), 0.0);
            }

            /* Slow leaky integral removes a DC centre offset left inside the
             * deadband while the proportional trim handles safety excursions.
             * The leak makes the correction a bounded transient pulse that
             * returns to the pure feed-forward ratio after recentering.
             * Limited to such small offsets it cannot wind up during a large
             * excursion and then overshoot into an underrun. */
            double ki     = DRIFT_CENTER_KI / (sample_rate * block);
            double offset = fmax(-DRIFT_BUF_DEADBAND_FRAC * block, fmin(DRIFT_BUF_DEADBAND_FRAC * block, raw_err));
            double inew = st->drift_center_i +
                          (ki * offset - st->drift_center_i / DRIFT_CENTER_LEAK_S) * dt;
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
        size_t needed = want > fifo ? want - fifo : 0;
        if (needed > st->src_buf_frames) needed = st->src_buf_frames;
        if (needed > avail) needed = avail;
        if (needed > 0) {
            size_t read = rx_read_ring(st, st->src_buf, needed, &skip);
            drift_src_push(&st->src, st->src_buf, read);
            /* The smoothed level lags behind the surplus that is gone now. */
            if (skip > 0) st->buf_smooth = st->drift_level - (double)skip;
            st->total_skipped += skip;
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
             * slow drift trim to rebuild it over many seconds.  The clocks
             * have not changed, so the learned ratio is kept. */
            ATOMIC_STORE_INT(&st->started, 0);
            drift_src_reset(&st->src);
            st->drift_ctrl_init = 0;
        }
        return;
    }

    size_t read;
    if (skip > 0) {
        read = rx_read_ring(st, st->fade_buf, (size_t)nframes, &skip);
        st->total_skipped += skip;
        for (size_t i = 0; i < read; i++) {
            for (int ch = 0; ch < st->channels; ch++) {
                outputs[ch][i] = st->fade_buf[i * (size_t)st->channels + (size_t)ch];
            }
        }
    } else {
        read = rb_read(&st->rb, outputs, (size_t)nframes);
    }
    if (read < (size_t)nframes) {
        size_t missing = (size_t)nframes - read;
        for (int ch = 0; ch < st->channels; ch++) {
            memset(outputs[ch] + read, 0, missing * sizeof(int32_t));
        }
        st->underruns++;
        /* Static-jitter re-prime: empty ring means we need to wait for
         * the configured jitter target before audio resumes. The user
         * chose this jitter size; we honor it consistently. */
        ATOMIC_STORE_INT(&st->started, 0);
    }
}

static int receiver_callback(const int32_t *const *inputs, int32_t *const *outputs, int nframes, void *userdata) {
    ReceiverState *st = (ReceiverState *)userdata;
    (void)inputs;

    if (nframes <= st->buffer_size) {
        receiver_block(st, outputs, nframes);
        return 0;
    }
    /* A device may ask for more than its nominal block (CoreAudio): the
     * staging buffers are sized for one block, so render it in pieces. */
    int32_t *part[MAX_CHANNELS];
    for (int off = 0; off < nframes; off += st->buffer_size) {
        int n = nframes - off < st->buffer_size ? nframes - off : st->buffer_size;
        for (int ch = 0; ch < st->channels; ch++) part[ch] = outputs[ch] + off;
        receiver_block(st, part, n);
    }
    return 0;
}

/* Compute the expected payload byte-count for a packet. */
static size_t expected_payload_bytes(int channels, int bit_depth, int num_samples) {
    return (size_t)num_samples * (size_t)channels * (size_t)pcm_bytes_per_sample(bit_depth);
}

/* The stream restarts from scratch: discard what is buffered (the audio
 * callback applies it, see rb_apply_reset) and forget the sender's clock. */
static void rx_reset_stream(ReceiverState *st) {
    st->have_last_timestamp    = 0;
    st->last_emitted_timestamp = 0;
    st->parity_gap             = 0;
    st->write_lag              = 0.0;
    st->write_lag_s            = 0.0;
    memset(&st->tx_burst, 0, sizeof(st->tx_burst));
    rate_reset(&st->tx_rate);
    tx_clock_publish(st);
    rb_request_reset(&st->rb);
}

/* Fill in for lost audio so the timeline stays intact.
 *
 * The buffer is never filled beyond its normal level this way.  After an
 * outage playback has run dry and the missing time has already been played as
 * silence; inserting all of it again would delay everything that follows by
 * the length of the outage, permanently.  Filling up to the level at which
 * playback starts, less the block that is just arriving, is useful though:
 * audio then resumes at once and with exactly the configured cushion. */
static void rx_conceal_frames(ReceiverState *st, uint64_t frames) {
    size_t target = (size_t)st->jitter_target_frames;
    size_t limit  = target + (size_t)st->buffer_size;
    size_t burst  = (size_t)ATOMIC_LOAD_INT(&st->tx_burst_frames);
    if (ATOMIC_LOAD_INT(&st->started)) {
        /* Running: leave room for packets that arrived early or in bursts. */
        limit += 2u * (burst > (size_t)st->buffer_size ? burst : (size_t)st->buffer_size);
    } else {
        limit = limit > burst ? limit - burst : target / 2; /* see start_frames in receiver_block() */
        /* The output is silent, a fade-out from the last sample would pop. */
        st->plc.fade_pos = st->plc.fade_frames;
    }
    size_t level = st->rb.frame_count - rb_available_write_frames(&st->rb);
    if (level >= limit) return;
    if (frames > (uint64_t)(limit - level)) frames = (uint64_t)(limit - level);

    while (frames > 0) {
        size_t chunk = frames < st->unpack_scratch_frames ? (size_t)frames : st->unpack_scratch_frames;
        plc_conceal(&st->plc, chunk, st->unpack_scratch);
        rb_write_interleaved(&st->rb, st->unpack_scratch, chunk);
        st->total_frames_rx += (uint64_t)chunk;
        frames -= (uint64_t)chunk;
    }
}

/* Determine how many frames a sequence gap actually represents.  The
 * sender's frame timestamp gives the exact count even when MTU chunking
 * produces packets of slightly different sizes (e.g. 241 -> 121+120);
 * using the next packet's num_samples would otherwise shift the timeline
 * by one frame per lost packet.  A difference of zero means that only FEC
 * parity packets were skipped.  Falls back to packet-count * nominal size
 * for malformed/hostile timestamp jumps. */
static uint64_t rx_gap_frames(const ReceiverState *st, uint32_t missing_packets, uint16_t packet_frames,
                              uint64_t timestamp) {
    uint64_t fallback = (uint64_t)missing_packets * (uint64_t)packet_frames;
    if (st->have_last_timestamp && timestamp >= st->last_emitted_timestamp) {
        uint64_t diff = timestamp - st->last_emitted_timestamp;
        if (diff <= fallback * 2u + 64u) return diff;
    }
    return fallback;
}

/* Unpack one data payload and append it to the playback ring. */
static void rx_deliver_payload(ReceiverState *st, uint16_t num_samples, const uint8_t *payload, size_t payload_len) {
    if (num_samples > st->unpack_scratch_frames) num_samples = (uint16_t)st->unpack_scratch_frames;
    size_t want_bytes = expected_payload_bytes(st->channels, st->bit_depth, num_samples);
    if (want_bytes > payload_len) want_bytes = payload_len;
    size_t n = pcm_unpack_interleaved(payload, want_bytes, st->channels, st->bit_depth, st->unpack_scratch,
                                      (int)st->unpack_scratch_frames);
    if (n == 0) return;
    plc_observe_packet(&st->plc, st->unpack_scratch, (int)n);

    rb_write_interleaved(&st->rb, st->unpack_scratch, n);
    st->total_frames_rx += (uint64_t)n;
    st->total_packets_rx++;

    if (st->cfg->verbose) {
        int32_t p = compute_peak_interleaved(st->unpack_scratch, st->channels, (int)n);
        if (p > st->peak_level) st->peak_level = p;
    }
}

/* Called by the FEC window, in sequence order, for each data packet: received,
 * recovered, or unrecoverably lost (payload == NULL). */
static void rx_emit_packet(uint32_t seq, uint16_t num_samples, const uint8_t *payload, int recovered, void *userdata) {
    ReceiverState *st = (ReceiverState *)userdata;

    /* Keep the sender timeline: exact for the packet that just arrived,
     * counted on for those released or given up along with it. */
    if (st->fec_input && seq == st->fec_input->seq) {
        st->last_emitted_timestamp = st->fec_input->timestamp + num_samples;
        st->have_last_timestamp    = 1;
    } else {
        st->last_emitted_timestamp += num_samples;
    }

    if (payload == NULL) {
        st->total_packets_lost++;
        st->total_packets_rx++;
        rx_conceal_frames(st, num_samples);
        return;
    }
    if (recovered) st->total_recovered++;
    /* A slot never holds more than payload_size bytes, whatever the header of
     * that packet claimed. */
    rx_deliver_payload(st, num_samples, payload, st->fec.payload_size);
}

/* Handle one validated packet of our stream format. */
static void rx_handle_packet(ReceiverState *st, const PcmHeader *hdr, const uint8_t *payload, size_t payload_len,
                             double now) {
    int      parity = (hdr->flags & PCM_FLAG_PARITY) != 0;
    uint32_t missing;
    double   packet_s = (double)hdr->num_samples / (double)st->sample_rate;

    RxSeqResult seq = rx_seq_check(&st->seq, hdr->seq, packet_s, now, &missing);
    if (seq == RX_SEQ_DUP) {
        st->total_dups++;
        return;
    }
    if (seq == RX_SEQ_FOREIGN) return;
    if (seq == RX_SEQ_LATE) st->total_reorders++;

    /* FEC only works if both ends use the same group size; a stream with
     * another layout is played without recovery instead of being "repaired"
     * with unrelated parity data. */
    int use_fec = st->fec_enabled && (unsigned)hdr->fec_group_size == st->cfg->fec_group_size;
    if (seq == RX_SEQ_RESTART || use_fec != st->fec_active) {
        if (seq == RX_SEQ_LATE) return;
        if (st->fec_enabled) fec_rx_reset(&st->fec);
        rx_reset_stream(st);
        st->fec_active = use_fec;
    }
    ATOMIC_STORE_INT(&st->fec_foreign, st->fec_enabled != (hdr->fec_group_size != 0) || (st->fec_enabled && !use_fec)
                                           ? (int)hdr->fec_group_size + 1
                                           : 0);

    if (seq != RX_SEQ_LATE && !parity) {
        uint32_t burst = burst_add(&st->tx_burst, hdr->num_samples, now, (double)st->sample_rate);
        uint64_t arrival;
        memcpy(&arrival, &now, sizeof(arrival));
        ATOMIC_STORE_REL(&st->tx_arrival, arrival);
        ATOMIC_STORE_INT(&st->tx_burst_frames, (int)burst);
        if (st->drift_comp_enabled) {
            /* End of packet: the last (least delayed) packet of a block then
             * marks the end of that block, however it was split. */
            rate_add(&st->tx_rate, hdr->timestamp + hdr->num_samples, now, (double)st->sample_rate);
            tx_track_lag(st, now);
        }
    }

    if (use_fec) {
        if (parity) st->fec_parity_rx++;
        else st->fec_data_rx++;
        if (payload_len != st->fec.payload_size) {
            /* New packet size: finish the old window, then resize. */
            fec_rx_flush(&st->fec, rx_emit_packet, st);
            if (fec_rx_set_payload_size(&st->fec, payload_len) != 0) return;
        }
        st->fec_input = hdr;
        fec_rx_process(&st->fec, hdr->seq, parity, hdr->num_samples, payload, payload_len, rx_emit_packet, st);
        st->fec_input = NULL;
        if (st->drift_comp_enabled) tx_clock_publish(st);
        return;
    }

    /* Without FEC, gaps are concealed immediately and late packets are
     * dropped.  There is deliberately no reorder hold buffer because any
     * wait for a missing packet adds latency to the live audio path. */
    if (seq == RX_SEQ_LATE) return;
    /* Parity we cannot use still reveals that packets before it were lost;
     * the next data packet tells how much audio that was. */
    missing += st->parity_gap;
    st->parity_gap = parity ? missing : 0;
    if (parity) return;
    if (missing > 0) {
        uint64_t frames = rx_gap_frames(st, missing, hdr->num_samples, hdr->timestamp);
        uint64_t lost   = (frames + hdr->num_samples - 1u) / hdr->num_samples;
        st->total_packets_lost += lost;
        st->total_packets_rx += lost;
        rx_conceal_frames(st, frames);
    }
    rx_deliver_payload(st, hdr->num_samples, payload, payload_len);
    st->last_emitted_timestamp = hdr->timestamp + hdr->num_samples;
    st->have_last_timestamp    = 1;
    if (st->drift_comp_enabled) tx_clock_publish(st);
}

/* The receive loop runs on its own thread: the main thread prints the status
 * line, and a console write can block for as long as the user selects text or
 * scrolls. */
static void rx_network_thread(void *arg) {
    ReceiverState *st = (ReceiverState *)arg;
    rt_raise_thread_priority();

    double last_packet = mono_seconds();
    int    errors      = 0;
    while (!ATOMIC_LOAD_INT(&st->net_stop)) {
        PcmHeader      hdr;
        const uint8_t *payload     = NULL;
        size_t         payload_len = 0;
        int            r           = udp_receiver_recv(&st->rx, &hdr, &payload, &payload_len);
        double         now         = mono_seconds();
        if (r > 0) {
            rx_handle_packet(st, &hdr, payload, payload_len, now);
            last_packet = now;
        } else if (now - last_packet >= RX_REJOIN_INTERVAL_S) {
            udp_receiver_rejoin(&st->rx);
            last_packet = now;
        }
        if (r >= 0) {
            errors = 0;
        } else if (++errors >= RX_MAX_SOCKET_ERRORS) {
            /* Not a hiccup (interface reset, resume from sleep). */
            ATOMIC_STORE_INT(&st->net_failed, 1);
            break;
        } else {
            sleep_ms(10);
        }
    }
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
    while (app_should_run() && !ATOMIC_LOAD_INT(&st.audio->needs_restart)) {
        main_sleep_ms(200);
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

    int restart = ATOMIC_LOAD_INT(&st.audio->needs_restart);
    fprintf(stderr, "\nShutting down sender...\n");
    st.audio->vtable->stop(st.audio);
    st.audio->vtable->destroy(st.audio);
    free(st.audio);
    udp_sender_destroy(&st.tx);
    return restart ? RUN_RESTART : 0;
}

/* ----------------------------------------------------------------------
 *  Receiver main
 * ---------------------------------------------------------------------- */

/* Packets to keep buffered.  With FEC a lost packet is rebuilt when the parity
 * packet at the end of its group arrives, up to N-1 packets later; the buffer
 * has to bridge that wait on top of --jitter, up to the documented N+1. */
static unsigned rx_jitter_packets(const Config *cfg) {
    unsigned jitter = cfg->jitter_packets;
    unsigned group  = cfg->fec_group_size;
    if (group == 0 || jitter > group) return jitter;
    return group - 1 + (jitter < 2 ? jitter : 2);
}

static int run_receiver(Config *cfg) {
    ReceiverState st;
    int           result      = -1;
    int           net_started = 0, audio_started = 0;
    memset(&st, 0, sizeof(st));
    st.rx.sock            = ULLLAS_INVALID_SOCKET;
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
    if (!st.audio) goto cleanup;

    if (st.audio->vtable->init(st.audio, cfg->device_name, cfg->sample_rate, 0, st.channels,
                                NULL, cfg->out_channel_map, (int)cfg->buffer_size,
                                receiver_callback, &st) != 0) {
        fprintf(stderr, "Failed to init audio\n");
        goto cleanup;
    }

    st.buffer_size = st.audio->buffer_size;
    st.sample_rate = (int)st.audio->sample_rate;
    if ((unsigned int)st.buffer_size != cfg->buffer_size) {
        fprintf(stderr, "Warning: requested buffer size %u, driver uses %d\n", cfg->buffer_size, st.buffer_size);
    }
    if ((unsigned int)st.sample_rate != cfg->sample_rate) {
        fprintf(stderr, "Warning: requested sample rate %u, driver uses %d\n", cfg->sample_rate, st.sample_rate);
    }

    {
        st.jitter_target_frames = (int)rx_jitter_packets(cfg) * st.buffer_size;
        /* The SRC filter history is tiny (~0.3 ms) and lives inside the
         * configured jitter delay; it must not add another full packet of
         * playback latency.  Only tiny buffer sizes need a floor so the
         * resampler always has its TAPS history available. */
        if (cfg->drift_comp && st.jitter_target_frames < DRIFT_SRC_TAPS + 2) {
            st.jitter_target_frames = DRIFT_SRC_TAPS + 2;
        }
    }
    rx_reset_trim(&st);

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
        goto cleanup;
    }

    /* Use a generous unpack scratch that fits any single MTU-sized
     * packet plus a comfort margin. */
    st.unpack_scratch_frames = (size_t)max_per_pkt;
    if (st.unpack_scratch_frames < (size_t)st.buffer_size) {
        st.unpack_scratch_frames = (size_t)st.buffer_size;
    }
    st.unpack_scratch = (int32_t *)calloc(st.unpack_scratch_frames * (size_t)st.channels, sizeof(int32_t));
    if (!st.unpack_scratch) goto cleanup;
    plc_init(&st.plc, st.channels, (unsigned)st.sample_rate, cfg->plc ? 1 : 0);
    rate_reset(&st.tx_rate);
    rate_reset(&st.rx_rate);
    tx_clock_publish(&st);

    /* The SRC input staging buffer and internal FIFO must hold a full
     * receiver block even at the most extreme supported ratio. */
    double max_step   = 1.0 / (1.0 - DRIFT_MAX_RATIO_DEV);
    size_t max_input  = (size_t)ceil((double)st.buffer_size * max_step) + (size_t)DRIFT_SRC_TAPS + 64u;
    st.src_buf_frames = max_input;
    st.fade_buf       = (int32_t *)calloc(2u * st.src_buf_frames * (size_t)st.channels, sizeof(int32_t));
    if (!st.fade_buf) goto cleanup;

    if (st.drift_comp_enabled) {
        drift_src_init_capacity(&st.src, st.channels, max_input + 256u);
        st.src_ratio          = 1.0;
        st.buf_smooth         = (double)st.jitter_target_frames + (double)st.buffer_size;
        st.feed_smooth        = 1.0;
        st.drift_ctrl_init    = 0;
        st.drift_feed_ready   = 0;
        st.src_buf = (int32_t *)calloc(st.src_buf_frames * (size_t)st.channels, sizeof(int32_t));
        if (!st.src_buf || !st.src.buf) {
            fprintf(stderr, "Failed to allocate drift SRC buffer\n");
            goto cleanup;
        }
    }

    /* Slots are sized for any packet; the actual payload size follows the
     * sender, whose audio buffer need not match ours. */
    if (st.fec_enabled && fec_rx_init(&st.fec, (int)cfg->fec_group_size,
                                      expected_payload_bytes(st.channels, st.bit_depth, max_per_pkt)) != 0) {
        fprintf(stderr, "Failed to init FEC receiver\n");
        goto cleanup;
    }

    rt_lock_memory();

#ifdef ULLLAS_TEST_BACKEND
    {
        const char *tp = getenv("ULLLAS_TEST_TELEMETRY");
        if (tp && *tp) {
            st.telemetry_rows = (TelemetryRow *)malloc(TELEMETRY_ROWS * sizeof(TelemetryRow));
            if (!st.telemetry_rows) goto cleanup;
            memset(st.telemetry_rows, 0, TELEMETRY_ROWS * sizeof(TelemetryRow)); /* touch it now */
            st.telemetry = fopen(tp, "w");
            st.telemetry_start = test_backend_now_seconds();
        }
    }
#endif

    if (st.audio->vtable->start(st.audio) != 0) {
        fprintf(stderr, "Failed to start audio\n");
        goto cleanup;
    }
    audio_started = 1;

    /* Open the socket only now that audio is running: whatever a live sender
     * delivers while the driver starts up would queue in the socket and come
     * out as extra latency. */
    const char *mcast = (cfg->use_multicast && cfg->target_addr[0] != '\0') ? cfg->target_addr : NULL;
    if (udp_receiver_init(&st.rx, cfg->bind_addr, cfg->port, mcast, cfg->iface_addr, cfg->use_multicast,
                          st.sample_rate, st.channels, st.bit_depth, max_per_pkt) != 0) {
        fprintf(stderr, "Failed to init network receiver\n");
        goto cleanup;
    }
    if (rt_thread_start(&st.net_thread, rx_network_thread, &st) != 0) {
        fprintf(stderr, "Failed to start network thread\n");
        goto cleanup;
    }
    net_started = 1;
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

    time_t last_status      = time(NULL);
    time_t suite_start_time = last_status;
    int    fec_noted        = 0;
    uint64_t format_noted   = 0;
    (void)suite_start_time;
    st.buf_min = (size_t)-1;
    while (app_should_run() && !ATOMIC_LOAD_INT(&st.audio->needs_restart) && !ATOMIC_LOAD_INT(&st.net_failed)) {
        main_sleep_ms(100);
#ifdef ULLLAS_TEST_BACKEND
        telemetry_write(&st);
#endif

        int foreign = ATOMIC_LOAD_INT(&st.fec_foreign);
        if (foreign && foreign != fec_noted) {
            fprintf(stderr, "Note: sender uses --fec %d but this receiver --fec %u; playing without loss recovery.\n",
                    foreign - 1, cfg->fec_group_size);
        }
        fec_noted = foreign;

        uint64_t format = ATOMIC_LOAD_ACQ(&st.rx.foreign_format);
        if (format != format_noted) {
            fprintf(stderr,
                    "Note: ignoring a stream with %u ch @ %u Hz, %u-bit; this receiver is set to %d ch @ %d Hz, "
                    "%d-bit. Both ends must match.\n",
                    (unsigned)(format >> 8 & 0xFF), (unsigned)(format >> 16), (unsigned)(format & 0xFF), st.channels,
                    st.sample_rate, st.bit_depth);
        }
        format_noted = format;

        time_t now = time(NULL);
        if (now - last_status >= STATUS_INTERVAL_S) {
            last_status        = now;
            uint64_t recovered = st.total_recovered;
            uint64_t lost      = st.total_packets_lost;

            /* No callback since the last report leaves buf_min unset. */
            size_t lo = st.buf_min == (size_t)-1 ? 0 : st.buf_min;
            size_t hi = st.buf_max;
            if (st.buf_display < 1.0)
                st.buf_display = (double)(lo + hi) * 0.5;
            else
                st.buf_display = st.buf_display * 0.7 + (double)(lo + hi) * 0.15;
            unsigned buf_disp = (unsigned)(st.buf_display + 0.5);
            unsigned buf_lo   = (unsigned)lo;
            unsigned buf_hi   = (unsigned)hi;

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

    ATOMIC_STORE_INT(&st.net_stop, 1);
    rt_thread_join(&st.net_thread);
    net_started = 0;
    result      = ATOMIC_LOAD_INT(&st.audio->needs_restart) || ATOMIC_LOAD_INT(&st.net_failed) ? RUN_RESTART : 0;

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

cleanup:
    if (net_started) {
        ATOMIC_STORE_INT(&st.net_stop, 1);
        rt_thread_join(&st.net_thread);
    }
    if (st.audio) {
        if (audio_started) st.audio->vtable->stop(st.audio);
#ifdef ULLLAS_TEST_BACKEND
        telemetry_write(&st);
        if (st.telemetry) fclose(st.telemetry);
        free(st.telemetry_rows);
#endif
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
    }
    udp_receiver_destroy(&st.rx);
    fec_rx_destroy(&st.fec);
    free(st.unpack_scratch);
    free(st.src_buf);
    free(st.fade_buf);
    drift_src_destroy(&st.src);
    rb_destroy(&st.rb);
    return result;
}

int main(int argc, char **argv) {
    (void)mono_seconds(); /* latch the timer frequency while single-threaded */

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

    /* Rebuild the stream when the audio device or server asks for it or goes
     * away. Once a stream has been running, keep retrying: the driver may
     * take a while to come back. */
    int rc, recovering = 0;
    for (;;) {
        rc = cfg.is_sender ? run_sender(&cfg) : run_receiver(&cfg);
        if (rc == RUN_RESTART) recovering = 1;
        else if (rc == 0 || !recovering) break;
        fprintf(stderr, "Audio device or network was reset - reinitialising...\n");
        for (int i = 0; i < 10 && app_should_run(); i++) main_sleep_ms(100);
        if (!app_should_run()) {
            rc = 0;
            break;
        }
    }
#ifdef _WIN32
    InterlockedExchange(&g_finished, 1);
#endif
    return rc;
}
