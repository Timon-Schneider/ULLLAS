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

/* Least-squares rate estimator used for clock-drift feed-forward.  Fitting
 * many packet timestamps (rather than comparing two endpoints) averages out
 * network/scheduler jitter enough to resolve tens of ppm. */
#define RATE_WINDOW 512
typedef struct {
    double t[RATE_WINDOW];
    double f[RATE_WINDOW];
    int    count;
    int    idx;
    int    since_calc;
    double last_f;
    double rate;
    int    valid;
} RateEstimator;

static void rate_reset(RateEstimator *e) {
    memset(e, 0, sizeof(*e));
    e->rate = 1.0;
}

static void rate_add(RateEstimator *e, uint64_t frames, double t, double nominal_rate) {
    double f = (double)frames;
    if (e->count > 0 && f < e->last_f) rate_reset(e);
    if (e->count > 0 && f == e->last_f) return;
    e->t[e->idx] = t;
    e->f[e->idx] = f;
    e->idx       = (e->idx + 1) % RATE_WINDOW;
    if (e->count < RATE_WINDOW) e->count++;
    e->last_f = f;
    e->since_calc++;

    if (e->count >= 256 && e->since_calc >= 32) {
        e->since_calc = 0;
        int    n    = e->count;
        double st   = 0.0, sf = 0.0;
        for (int i = 0; i < n; i++) {
            int k = (e->idx - n + i + RATE_WINDOW) % RATE_WINDOW;
            st += e->t[k];
            sf += e->f[k];
        }
        double mt = st / (double)n;
        double mf = sf / (double)n;
        double cov = 0.0, var = 0.0;
        for (int i = 0; i < n; i++) {
            int    k = (e->idx - n + i + RATE_WINDOW) % RATE_WINDOW;
            double dt = e->t[k] - mt;
            cov += dt * (e->f[k] - mf);
            var += dt * dt;
        }
        if (var > 1e-9 && nominal_rate > 0.0) {
            double r = (cov / var) / nominal_rate;
            if (r > 0.9 && r < 1.1) {
                e->rate  = r;
                e->valid = 1;
            }
        }
    }
}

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

#define RX_RB_FRAMES 16384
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
    if (st->drift_comp_enabled)
        rate_add(&st->rx_rate, st->audio_frames, mono_seconds(), (double)st->sample_rate);

#ifdef ULLLAS_TEST_BACKEND
    if (st->telemetry) {
        double now = test_backend_now_seconds();
        size_t fifo = st->drift_comp_enabled ? drift_src_avail(&st->src) : 0;
        fprintf(st->telemetry,
                "{\"t\":%.6f,\"abs\":%.6f,\"frame\":%llu,\"nframes\":%d,\"avail\":%zu,\"fifo\":%zu,"
                "\"total\":%zu,\"target\":%d,\"started\":%d,\"drift\":%d,\"ratio\":%.9f,"
                "\"tx_rate\":%.9f,\"rx_rate\":%.9f,\"underruns\":%d,\"src_starved\":%llu}\n",
                now - st->telemetry_start, now, (unsigned long long)st->telemetry_frames, nframes,
                avail, fifo, avail + fifo, st->jitter_target_frames, st->started,
                st->drift_comp_enabled, st->src_ratio, st->tx_rate.rate, st->rx_rate.rate,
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
        if (avail >= (size_t)st->jitter_target_frames) {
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
            st->buf_smooth        = (double)st->jitter_target_frames;
            st->src_reset_pending = 0;
        }

        {
            size_t target = (size_t)st->jitter_target_frames;
            /* The SRC FIFO is part of the total buffered audio.  Looking at
             * the ring alone makes the controller think the buffer is always
             * empty, so it keeps raising the ratio and bends the pitch. */
            double buffered = (double)avail + (double)drift_src_avail(&st->src);
            /* Long averaging (~1.3 s) and a low-gain P-only controller.
             * The instantaneous buffer sawtooths by one packet as packets
             * arrive.  Reacting to that at audio rate bends the pitch; a
             * slow proportional term settles at a small constant buffer
             * offset and needs no integral windup. */
            st->buf_smooth = st->buf_smooth * 0.998 + buffered * 0.002;
            double norm_err = (st->buf_smooth - (double)target)
                            / (double)st->buffer_size;

            /* Feed-forward the measured sender/receiver clock ratio.  The
             * timestamp regression removes the steady-state pitch offset;
             * the buffer term only has to correct residual estimation error.
             * This lets the PLL settle without integrator windup. */
            double feed = 1.0;
            if (st->tx_rate.valid && st->rx_rate.valid) {
                feed = st->rx_rate.rate / st->tx_rate.rate;
                if (feed > 1.002) feed = 1.002;
                if (feed < 0.998) feed = 0.998;
            }
            double rt = feed - norm_err * 0.0005;

            if (rt > 1.002) rt = 1.002;
            if (rt < 0.998) rt = 0.998;
            st->src_ratio = st->src_ratio * 0.999 + rt * 0.001;
            drift_src_set_ratio(&st->src, st->src_ratio);
        }

        /* Read one output block.  The extra FIFO target frames top the SRC
         * history up to taps+2; this needs no additional playback latency. */
        size_t base = (size_t)nframes;

        size_t fifo_avail  = drift_src_avail(&st->src);
        size_t needed      = base;

        if (fifo_avail < st->src_target_frames)
            needed += st->src_target_frames - fifo_avail;

        if (needed > st->src_buf_frames)
            needed = st->src_buf_frames;

        if (needed > avail)
            needed = avail;
        if (needed == 0)
            needed = 1;

        size_t read = rb_read_interleaved(&st->rb, st->src_buf, needed);
        if (read < needed) {
            st->underruns++;
        }

        /* Push only the frames the ring actually delivered. Pushing the
         * zero-padded block instead drained the SRC FIFO instantly on
         * every starved callback (push 1, consume ~256) and injected
         * silence into the middle of real audio. */
        if (read > 0) {
            drift_src_push(&st->src, st->src_buf, read);
        }

        size_t produced = 0;
        drift_src_process(&st->src, outputs, (size_t)nframes, &produced);
        if (produced < (size_t)nframes) st->src_starved++;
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

/* Called for each "emitted" packet (data, FEC-recovered, or unrecoverable). */
static void rx_emit_packet(uint32_t seq, uint16_t num_samples, const uint8_t *payload, int recovered, void *userdata) {
    ReceiverState *st = (ReceiverState *)userdata;

    st->total_packets_rx++;
    if (recovered) st->total_recovered++;

    /* Sender restart: the sender's sequence counter resets to 0, which
     * looks like a huge backwards jump.  A normal network reorder is only a
     * few packets backwards and must NOT reset the stream (doing so used to
     * destroy the ring buffer on every reordered WiFi packet). */
    if (st->have_last_seq && seq < st->last_emitted_seq) {
        uint32_t back = st->last_emitted_seq - seq;
        int restart = (back > 4096u) ||
                      (st->last_emitted_seq > 1024u && seq < 64u);
        if (restart) {
            st->have_last_seq    = 0;
            st->last_emitted_seq = 0;
            rate_reset(&st->tx_rate);
            rb_reset(&st->rb);
            st->started = 0;
            /* The drift SRC cursor must be re-primed too, otherwise it
             * keeps reading from a desynced position. Flag it and let
             * the audio callback do the reset - the SRC state is not
             * atomic and this runs on the network thread. */
            st->src_reset_pending = st->drift_comp_enabled;
        }
    }

    /* Duplicate / reorder filter (non-FEC path). */
    if (st->have_last_seq && seq == st->last_emitted_seq) {
        st->total_dups++;
        return;
    }
    if (st->have_last_seq && (int32_t)(seq - st->last_emitted_seq) < 0) {
        st->total_reorders++;
        return;
    }

    /* Fill PLC frames for any gap before this packet.  The FEC path already
     * emits an explicit NULL callback for every unrecoverable data slot, and
     * its sequence numbers skip parity packets, so a seq gap there is not a
     * data loss.  Filling it would insert a bogus PLC block after every FEC
     * group and permanently misalign the stream. */
    if (!st->fec_enabled && st->have_last_seq && seq > st->last_emitted_seq + 1) {
        uint32_t missing  = seq - st->last_emitted_seq - 1;
        uint16_t fill_len = num_samples;
        if (fill_len == 0) fill_len = (uint16_t)st->buffer_size;
        if (fill_len > st->unpack_scratch_frames) fill_len = (uint16_t)st->unpack_scratch_frames;
        st->total_packets_lost += missing;
        /* The ring can only hold a fraction of a second.  Filling a longer
         * outage would silently queue stale concealment and delay the live
         * stream by up to a ring length after recovery.  For gaps that large,
         * clear the ring and re-prime on the next real packet. */
        uint32_t max_fill = (uint32_t)(RX_RB_FRAMES / (fill_len ? fill_len : 1));
        if (max_fill > RX_MAX_GAP_FILL_PACKETS) max_fill = RX_MAX_GAP_FILL_PACKETS;
        if (missing > max_fill) {
            /* Huge gap (long outage or malformed seq).  Re-prime instead of
             * burning CPU on hours of silence. */
            rb_reset(&st->rb);
            st->started           = 0;
            st->have_last_seq     = 0;
            st->src_reset_pending = st->drift_comp_enabled;
        } else {
            for (uint32_t g = 0; g < missing; g++) {
                plc_conceal(&st->plc, (size_t)fill_len, st->unpack_scratch);
                rb_write_interleaved(&st->rb, st->unpack_scratch, (size_t)fill_len);
                st->total_frames_rx += (uint64_t)fill_len;
            }
        }
    }

    /* Unrecoverable loss reported by FEC: PLC-fill for this slot too. */
    if (payload == NULL) {
        uint16_t fill_len = num_samples;
        if (fill_len == 0) fill_len = (uint16_t)st->buffer_size;
        if (fill_len > st->unpack_scratch_frames) fill_len = (uint16_t)st->unpack_scratch_frames;
        plc_conceal(&st->plc, (size_t)fill_len, st->unpack_scratch);
        rb_write_interleaved(&st->rb, st->unpack_scratch, (size_t)fill_len);
        st->total_frames_rx += (uint64_t)fill_len;
        st->total_packets_lost++;
        st->last_emitted_seq = seq;
        st->have_last_seq    = 1;
        return;
    }

    /* Normal path: unpack into scratch, then write to ring buffer. */
    size_t want_bytes = expected_payload_bytes(st->channels, st->bit_depth, num_samples);
    if (num_samples > st->unpack_scratch_frames) {
        /* Should never happen with MTU-clamped sender, but cap defensively. */
        num_samples = (uint16_t)st->unpack_scratch_frames;
        want_bytes  = expected_payload_bytes(st->channels, st->bit_depth, num_samples);
    }
    size_t n = pcm_unpack_interleaved(payload, want_bytes, st->channels, st->bit_depth, st->unpack_scratch,
                                      (int)st->unpack_scratch_frames);
    if (n == 0) {
        st->last_emitted_seq = seq;
        st->have_last_seq    = 1;
        return;
    }
    plc_observe_packet(&st->plc, st->unpack_scratch, (int)n);

    rb_write_interleaved(&st->rb, st->unpack_scratch, n);
    st->total_frames_rx += (uint64_t)n;

    if (st->cfg->verbose) {
        int32_t p = compute_peak_interleaved(st->unpack_scratch, st->channels, (int)n);
        if (p > st->peak_level) st->peak_level = p;
    }

    st->last_emitted_seq = seq;
    st->have_last_seq    = 1;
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

    if (st.audio->vtable->init(st.audio, cfg->device_name, cfg->sample_rate, st.channels, 0, (int)cfg->buffer_size,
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

    if (st.audio->vtable->init(st.audio, cfg->device_name, cfg->sample_rate, 0, st.channels, (int)cfg->buffer_size,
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
        /* The SRC filter needs taps worth of history; this is 8 frames at
         * 48 kHz (~0.17 ms), not a whole extra packet. */
        if (cfg->drift_comp) st.jitter_target_frames += DRIFT_SRC_TAPS;
    }
    /* The SRC only needs its filter history, not a whole extra audio block:
     * each callback reads the block it is about to produce.  Keep the FIFO
     * at taps+2 frames so no extra playback latency is introduced. */
    st.src_target_frames = (size_t)DRIFT_SRC_TAPS + 2u;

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

    plc_init(&st.plc, st.channels, (unsigned)st.sample_rate, cfg->plc ? 1 : 0);
    rate_reset(&st.tx_rate);
    rate_reset(&st.rx_rate);

    if (st.drift_comp_enabled) {
        drift_src_init(&st.src, st.channels);
        st.src_ratio          = 1.0;
        st.buf_smooth         = (double)st.jitter_target_frames;
        st.src_buf_frames = 1024;
        if (st.src_target_frames + 256 > st.src_buf_frames)
            st.src_buf_frames = st.src_target_frames + 256;
        st.src_buf = (int32_t *)calloc(st.src_buf_frames * (size_t)st.channels, sizeof(int32_t));
        if (!st.src_buf) {
            fprintf(stderr, "Failed to allocate drift SRC buffer\n");
            free(st.unpack_scratch);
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
            st.audio->vtable->destroy(st.audio);
            free(st.audio);
            rb_destroy(&st.rb);
            return -1;
        }
    }

    const char *mcast = (cfg->use_multicast && cfg->target_addr[0] != '\0') ? cfg->target_addr : NULL;
    if (udp_receiver_init(&st.rx, cfg->bind_addr, cfg->port, mcast, cfg->iface_addr, cfg->use_multicast, st.channels,
                          st.bit_depth, max_per_pkt) != 0) {
        fprintf(stderr, "Failed to init network receiver\n");
        free(st.unpack_scratch);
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
    fprintf(stderr, "Waiting for stream (need %d frames to start)...\n", st.jitter_target_frames);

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
                rx_emit_packet(hdr.seq, hdr.num_samples, payload, 0, &st);
            }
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
