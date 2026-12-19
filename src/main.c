#include "audio.h"
#include "config.h"
#include "network.h"
#include "pcm_proto.h"
#include "plc.h"
#include "fec.h"
#include "ringbuffer.h"
#include "rt_thread.h"
#include "drift_src.h"
#include "ull_atomic.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include <limits.h>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <winsock2.h>
#define sleep_ms(ms) Sleep(ms)
static volatile LONG g_running = 1;
static BOOL WINAPI ctrl_handler(DWORD type) {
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
#include <pthread.h>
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

static double mono_seconds(void) {
    return rt_monotonic_seconds();
}

#define RX_RB_FRAMES 65536
#define STATUS_INTERVAL_S 2
#define RX_MAX_GAP_FILL_PACKETS 4096u
#define RX_TIMING_Q 64u
#define RX_RATE_WIN 256
#define RX_MIN_SRC_TARGET 18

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

static AudioBackend *create_audio_backend(const Config *cfg);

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
    /* Stats. Audio callback writes, status thread reads. */
    int32_t  peak_level;
    int      verbose;
    int      suspended_sent;
    uint64_t skipped_frames_total;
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

static int sender_callback(const int32_t *const *inputs, int32_t *const *outputs, int nframes,
                           const AudioTiming *timing, void *userdata) {
    SenderState *st = (SenderState *)userdata;
    (void)outputs;

    if (timing && timing->suspended) {
        if (!st->suspended_sent) {
            udp_sender_send_control(&st->tx, PCM_FLAG_SUSPEND);
            st->suspended_sent = 1;
        }
        return 0;
    }
    st->suspended_sent = 0;

    if (timing && timing->has_timing && timing->skipped_frames > 0 &&
        timing->skipped_frames < 100000000u) {
        st->tx.timestamp += (uint64_t)timing->skipped_frames;
        ull_atomic_add_u64(&st->skipped_frames_total, timing->skipped_frames);
    }

    /* Always mark the first packet of each callback as timed so receivers
     * can maintain timing observations even on backends without a hardware
     * cycle timestamp (dtime is then 0). */
    int timed = 1;
    uint32_t dtime = (timing && timing->has_dtime) ? timing->dtime_us : 0;
    udp_sender_send_planar(&st->tx, inputs, st->channels, nframes, timed, dtime);

    if (st->verbose) {
        ull_atomic_store_i32_relaxed(&st->peak_level, compute_peak_planar(inputs, st->channels, nframes));
    }
    return 0;
}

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

    uint64_t last_status_frames = 0;
    time_t   last_status_time   = time(NULL);
    time_t   suite_start_time   = last_status_time;
    (void)suite_start_time;
    while (app_should_run() && !st.audio->failed) {
        sleep_ms(200);
        if (!app_should_run() || st.audio->failed) break;
        time_t now = time(NULL);
        if (now - last_status_time < STATUS_INTERVAL_S) continue;
        last_status_time      = now;
        uint64_t frames       = ull_atomic_load_u64_acquire((uint64_t *)&st.tx.total_frames_tx);
        uint64_t errs         = ull_atomic_load_u64_acquire((uint64_t *)&st.tx.total_send_errors);
        uint64_t parity_count = ull_atomic_load_u64_acquire((uint64_t *)&st.tx.total_fec_parity_tx);
        (void)last_status_frames;
        last_status_frames = frames;
        if (cfg->verbose) {
            fprintf(stderr, "\rTX: %llu frames, %llu sends with errors, FEC parity %llu, peak %d          \n",
                    (unsigned long long)frames, (unsigned long long)errs, (unsigned long long)parity_count,
                    (int)ull_atomic_load_i32_acquire(&st.peak_level));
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
                         (unsigned long long)ull_atomic_load_u64_acquire((uint64_t *)&st.tx.total_packets_tx),
                         (unsigned long long)errs, (unsigned long long)parity_count);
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
                     "\"fec_parity_tx\":%llu,\"skipped_frames\":%llu}",
                     st.channels, st.sample_rate, cfg->bit_depth, st.buffer_size, fec,
                     (unsigned long long)ull_atomic_load_u64_acquire((uint64_t *)&st.tx.total_frames_tx),
                     (unsigned long long)ull_atomic_load_u64_acquire((uint64_t *)&st.tx.total_packets_tx),
                     (unsigned long long)ull_atomic_load_u64_acquire((uint64_t *)&st.tx.total_send_errors),
                     (unsigned long long)ull_atomic_load_u64_acquire((uint64_t *)&st.tx.total_fec_parity_tx),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.skipped_frames_total));
            test_stats_write(stats_path, json);
        }
    }
#endif

    fprintf(stderr, "\nShutting down sender...\n");
    st.audio->vtable->stop(st.audio);
    udp_sender_send_control(&st.tx, PCM_FLAG_TERMINATE);
    int failed = st.audio->failed;
    st.audio->vtable->destroy(st.audio);
    free(st.audio);
    udp_sender_destroy(&st.tx);
    return failed ? 1 : 0;
}

/* ----------------------------------------------------------------------
 *  Receiver
 * ---------------------------------------------------------------------- */

typedef struct {
    uint64_t frame;
    double   t;
} TimingObs;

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

    /* Network-thread-owned sequence / loss detection. */
    uint32_t last_emitted_seq;
    int      have_last_seq;
    uint64_t last_emitted_timestamp;
    int      have_last_timestamp;

    /* Cross-thread reset/timing snapshot. */
    int32_t  stream_reset_pending;
    uint64_t reset_target_write;
    int32_t  stream_suspended;
    int32_t  stop_requested;
    int32_t  net_error;
    int32_t  config_errors;
    uint32_t timing_write;
    uint32_t timing_read;
    TimingObs timing_q[RX_TIMING_Q];
    int      drift_comp_enabled;

    /* Network-thread-owned producer state for timing observations. */
    uint64_t last_timing_frame;
    int      have_last_timing_frame;

    /* Audio-callback-owned SRC/clock loop state. */
    DriftSrc src;
    int      src_ready;
    double   src_ratio_scratch;
    uint64_t src_ratio_bits;
    double   loop_z3;    /* delay-lock PI integrator */
    double   fill_smooth; /* low-pass filtered pre-consume ring fill */
    int      loop_state; /* 0 waiting sync, 1 locked */
    double   base_ratio;
    /* Sender-arrival and receiver-callback rate estimators for clock-drift
     * feedforward.  Audio-callback-owned fixed-size windows, no allocation. */
    double   snd_win_t[RX_RATE_WIN];
    uint64_t snd_win_f[RX_RATE_WIN];
    int      snd_win_head;
    int      snd_win_count;
    double   rx_dt_win[RX_RATE_WIN];
    int      rx_dt_head;
    int      rx_dt_count;
    double   rx_prev_t_loop;
    int      rx_have_prev_t_loop;
    double   ratio_ff;
    int      ratio_ff_valid;
    int      started;
    int      starving;
    float   *src_in_f;
    float   *src_out_f;
    size_t   src_in_capacity_frames;
    size_t   src_out_frames;
    uint64_t audio_frames;

    /* Audio-callback-owned min/max, read after audio is stopped. */
    size_t buf_min;
    size_t buf_max;
    uint64_t last_avail;

    /* Pre-allocated unpacking scratch (interleaved int32). */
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
    uint64_t underruns;
    uint64_t src_starved;
    uint64_t dropped_frames;
    uint64_t skipped_frames;
    int32_t  peak_level;

    /* Test-only high-rate buffer/pitch telemetry. */
    FILE    *telemetry;
    double   telemetry_start;
    uint64_t telemetry_frames;
    uint64_t telemetry_lines;
} ReceiverState;

static double rx_get_src_ratio(ReceiverState *st) {
    uint64_t bits = ull_atomic_load_u64_acquire(&st->src_ratio_bits);
    double d;
    memcpy(&d, &bits, sizeof(d));
    return d;
}

static void rx_set_src_ratio(ReceiverState *st, double ratio) {
    st->src_ratio_scratch = ratio;
    uint64_t bits;
    memcpy(&bits, &ratio, sizeof(bits));
    ull_atomic_store_u64_release(&st->src_ratio_bits, bits);
}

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

static size_t expected_payload_bytes(int channels, int bit_depth, int num_samples) {
    return (size_t)num_samples * (size_t)channels * (size_t)pcm_bytes_per_sample(bit_depth);
}

static int rx_restart_jump(const ReceiverState *st, uint32_t seq) {
    if (!st->have_last_seq) return 0;
    int32_t diff = (int32_t)(seq - st->last_emitted_seq);
    if (diff >= 0) return 0;
    uint32_t back = (diff == INT32_MIN) ? 0x80000000u : (uint32_t)(-diff);
    return (diff < -4096) || (seq < 64u && back > 8u);
}

static void rx_reset_stream(ReceiverState *st) {
    st->have_last_seq             = 0;
    st->last_emitted_seq          = 0;
    st->have_last_timestamp       = 0;
    st->last_emitted_timestamp    = 0;
    st->have_last_timing_frame    = 0;
    st->last_timing_frame         = 0;
    /* Remember the ring write position at start of the new stream.  The audio
     * callback moves read_frames to this point (consumer-owned), preserving
     * any new-stream frames written at or after it. */
    uint64_t target = rb_write_frames_total(&st->rb);
    ull_atomic_store_u64_release(&st->reset_target_write, target);
    ull_atomic_store_i32_release(&st->stream_reset_pending, 1);
}

static void rx_push_timing(ReceiverState *st, uint64_t frame, double arrival_s, uint32_t tx_time_us,
                           uint32_t sender_period) {
    if (!st->drift_comp_enabled) return;
    if (st->have_last_timing_frame && frame <= st->last_timing_frame) return;
    st->last_timing_frame = frame;
    st->have_last_timing_frame = 1;
    /* Subtract the sender's in-cycle transmit delay so the observation
     * reflects the network arrival of the audio block boundary. */
    double corrected = arrival_s - (double)tx_time_us * 1e-6;
    (void)sender_period;

    uint32_t w = ull_atomic_load_u32_relaxed(&st->timing_write);
    uint32_t r = ull_atomic_load_u32_acquire(&st->timing_read);
    if (w - r >= RX_TIMING_Q) return; /* keep latest history; next timed packet follows */
    st->timing_q[w & (RX_TIMING_Q - 1u)].frame = frame;
    st->timing_q[w & (RX_TIMING_Q - 1u)].t     = corrected;
    ull_atomic_store_u32_release(&st->timing_write, w + 1u);
}

static void rx_conceal_block(ReceiverState *st, uint16_t fill_len) {
    if (fill_len == 0) fill_len = (uint16_t)st->buffer_size;
    if (fill_len > st->unpack_scratch_frames) fill_len = (uint16_t)st->unpack_scratch_frames;
    plc_conceal(&st->plc, (size_t)fill_len, st->unpack_scratch);
    size_t written = rb_write_interleaved(&st->rb, st->unpack_scratch, (size_t)fill_len);
    if (written < (size_t)fill_len) {
        ull_atomic_add_u64(&st->dropped_frames, (uint64_t)((size_t)fill_len - written));
        rx_reset_stream(st);
        return;
    }
    ull_atomic_add_u64(&st->total_frames_rx, (uint64_t)fill_len);
}

static void rx_conceal_frames(ReceiverState *st, uint64_t frames) {
    while (frames > 0) {
        size_t chunk = (size_t)frames;
        if (chunk > st->unpack_scratch_frames) chunk = st->unpack_scratch_frames;
        if (chunk == 0) break;
        rx_conceal_block(st, (uint16_t)chunk);
        frames -= (uint64_t)chunk;
        if (ull_atomic_load_i32_acquire(&st->stream_reset_pending)) break;
    }
}

static uint64_t rx_gap_frames_from_ts(const ReceiverState *st, uint32_t missing_packets, uint16_t fallback_frames,
                                      uint64_t timestamp, int have_timestamp) {
    uint64_t fallback = (uint64_t)missing_packets * (uint64_t)fallback_frames;
    if (have_timestamp && st->have_last_timestamp && timestamp > st->last_emitted_timestamp) {
        uint64_t diff = timestamp - st->last_emitted_timestamp;
        uint64_t cap  = fallback * 2u + 64u;
        if (diff <= cap && diff <= (uint64_t)RX_RB_FRAMES) return diff;
    }
    return fallback;
}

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
    if (n == 0) {
        st->last_emitted_seq = seq;
        st->have_last_seq    = 1;
        return;
    }

    plc_observe_packet(&st->plc, st->unpack_scratch, (int)n);

    size_t written = rb_write_interleaved(&st->rb, st->unpack_scratch, n);
    if (written < n) {
        ull_atomic_add_u64(&st->dropped_frames, (uint64_t)(n - written));
        rx_reset_stream(st);
        return;
    }
    ull_atomic_add_u64(&st->total_frames_rx, (uint64_t)n);
    ull_atomic_add_u64(&st->total_packets_rx, 1);
    if (have_timestamp) {
        st->last_emitted_timestamp = timestamp + (uint64_t)n;
        st->have_last_timestamp    = 1;
    }
    if (st->cfg->verbose) {
        int32_t p = compute_peak_interleaved(st->unpack_scratch, st->channels, (int)n);
        if (p > ull_atomic_load_i32_relaxed(&st->peak_level)) {
            ull_atomic_store_i32_relaxed(&st->peak_level, p);
        }
    }
    st->last_emitted_seq = seq;
    st->have_last_seq    = 1;
}

/* Called for each FEC-emitted packet (data, recovered, or unrecoverable). */
static void rx_emit_packet(uint32_t seq, uint16_t num_samples, const uint8_t *payload, int recovered,
                           uint64_t timestamp, int have_timestamp, void *userdata) {
    ReceiverState *st = (ReceiverState *)userdata;

    if (recovered) ull_atomic_add_u64(&st->total_recovered, 1);

    if (st->have_last_seq) {
        int32_t diff = (int32_t)(seq - st->last_emitted_seq);
        if (rx_restart_jump(st, seq)) {
            rx_reset_stream(st);
        } else if (diff == 0) {
            ull_atomic_add_u64(&st->total_dups, 1);
            return;
        } else if (diff < 0) {
            ull_atomic_add_u64(&st->total_reorders, 1);
            return;
        }
    }

    if (payload == NULL) {
        uint16_t fill_len = num_samples;
        if (fill_len == 0) fill_len = (uint16_t)st->buffer_size;
        if (fill_len > st->unpack_scratch_frames) fill_len = (uint16_t)st->unpack_scratch_frames;
        rx_conceal_block(st, fill_len);
        ull_atomic_add_u64(&st->total_packets_lost, 1);
        ull_atomic_add_u64(&st->total_packets_rx, 1);
        st->last_emitted_seq = seq;
        st->have_last_seq    = 1;
        return;
    }

    rx_deliver_payload(st, seq, num_samples, payload,
                       expected_payload_bytes(st->channels, st->bit_depth, num_samples),
                       timestamp, have_timestamp);
}

/* Non-FEC path: gaps are concealed immediately; late packets are dropped. */
static void rx_handle_nonfec_packet(ReceiverState *st, uint32_t seq, uint16_t num_samples, uint64_t timestamp,
                                    const uint8_t *payload, size_t payload_len) {
    if (st->have_last_seq) {
        if (rx_restart_jump(st, seq)) {
            rx_reset_stream(st);
        } else {
            int32_t diff = (int32_t)(seq - st->last_emitted_seq);
            if (diff == 0) {
                ull_atomic_add_u64(&st->total_dups, 1);
                return;
            }
            if (diff < 0) {
                ull_atomic_add_u64(&st->total_reorders, 1);
                return;
            }
        }
    }

    if (!st->have_last_seq) {
        rx_deliver_payload(st, seq, num_samples, payload, payload_len, timestamp, 1);
        return;
    }

    int32_t gap = (int32_t)(seq - st->last_emitted_seq);
    uint32_t missing = gap > 1 ? (uint32_t)(gap - 1) : 0;
    uint64_t ts_gap = 0;
    if (st->have_last_timestamp && timestamp > st->last_emitted_timestamp) {
        ts_gap = timestamp - st->last_emitted_timestamp;
    }

    if (missing > 0 || ts_gap > 0) {
        if (missing > 0) ull_atomic_add_u64(&st->total_reorders, 1);
        uint16_t fill_len = num_samples;
        if (fill_len == 0) fill_len = (uint16_t)st->buffer_size;
        if (fill_len > st->unpack_scratch_frames) fill_len = (uint16_t)st->unpack_scratch_frames;

        uint32_t max_fill = (uint32_t)(RX_RB_FRAMES / (fill_len ? fill_len : 1));
        if (max_fill > RX_MAX_GAP_FILL_PACKETS) max_fill = RX_MAX_GAP_FILL_PACKETS;
        if ((missing > max_fill) || ts_gap > (uint64_t)RX_RB_FRAMES) {
            rx_reset_stream(st);
        } else {
            uint64_t missing_frames = 0;
            if (ts_gap > 0) {
                missing_frames = ts_gap;
            } else if (missing > 0) {
                missing_frames = rx_gap_frames_from_ts(st, missing, fill_len, timestamp, 1);
            }
            if (missing_frames > (uint64_t)RX_RB_FRAMES) missing_frames = 0;
            if (missing_frames > 0) rx_conceal_frames(st, missing_frames);
            if (missing > 0) {
                ull_atomic_add_u64(&st->total_packets_lost, missing);
                ull_atomic_add_u64(&st->total_packets_rx, missing);
            }
            st->last_emitted_seq = seq - 1u;
            st->have_last_seq    = 1;
        }
    }
    rx_deliver_payload(st, seq, num_samples, payload, payload_len, timestamp, 1);
}

static void receiver_zero_outputs(int32_t *const *outputs, int channels, int nframes) {
    for (int ch = 0; ch < channels; ch++) {
        memset(outputs[ch], 0, (size_t)nframes * sizeof(int32_t));
    }
}

static void rx_prepare_start(ReceiverState *st, const AudioTiming *timing) {
    st->started = 1;
    st->starving = 0;
    if (st->drift_comp_enabled) {
        if (!st->src_ready) {
            drift_src_prefill(&st->src);
            drift_src_set_rrfilt(&st->src, 1.0);
            drift_src_set_ratio(&st->src, 1.0);
            st->src_ready = 1;
        }
        st->loop_state = 0;
        st->loop_z3 = 0.0;
        st->fill_smooth = 0.0;
        rx_set_src_ratio(st, 1.0);
    }
    (void)timing;
}

static int receiver_callback(const int32_t *const *inputs, int32_t *const *outputs, int nframes,
                             const AudioTiming *timing, void *userdata) {
    ReceiverState *st = (ReceiverState *)userdata;
    (void)inputs;

    size_t avail = rb_available_read_frames(&st->rb);
    double t_loop = mono_seconds();
#ifdef ULLLAS_TEST_BACKEND
    t_loop = test_backend_rx_timestamp(t_loop);
#endif
    double nominal_period = st->sample_rate > 0
                                ? (double)nframes / (double)st->sample_rate
                                : 0.0;
    if (st->rx_have_prev_t_loop && nominal_period > 0.0) {
        double d = t_loop - st->rx_prev_t_loop;
        /* Ignore scheduler/timestamp outliers; keep a long mean period. */
        if (d > 0.5 * nominal_period && d < 1.5 * nominal_period) {
            st->rx_dt_win[st->rx_dt_head] = d;
            st->rx_dt_head = (st->rx_dt_head + 1) % RX_RATE_WIN;
            if (st->rx_dt_count < RX_RATE_WIN) st->rx_dt_count++;
        }
    }
    st->rx_prev_t_loop = t_loop;
    st->rx_have_prev_t_loop = 1;

    if (avail < st->buf_min) st->buf_min = avail;
    if (avail > st->buf_max) st->buf_max = avail;
    ull_atomic_store_u64_relaxed(&st->last_avail, (uint64_t)avail);

#ifdef ULLLAS_TEST_BACKEND
    if (st->telemetry) {
        double now = test_backend_now_seconds();
        size_t fifo = 0;
        size_t total = avail + fifo;
        fprintf(st->telemetry,
                "{\"t\":%.6f,\"abs\":%.6f,\"frame\":%llu,\"nframes\":%d,\"avail\":%zu,\"fifo\":%zu,"
                "\"total\":%zu,\"target\":%d,\"started\":%d,\"drift\":%d,\"ratio\":%.9f,"
                "\"tx_rate\":%.9f,\"rx_rate\":%.9f,\"tx_unc\":%.3f,\"rx_unc\":%.3f,"
                "\"underruns\":%llu,\"src_starved\":%llu}\n",
                now - st->telemetry_start, now, (unsigned long long)st->telemetry_frames, nframes,
                avail, fifo, total, st->jitter_target_frames, st->started,
                st->drift_comp_enabled, rx_get_src_ratio(st), 1.0, 1.0, 0.0, 0.0,
                (unsigned long long)ull_atomic_load_u64_acquire(&st->underruns),
                (unsigned long long)ull_atomic_load_u64_acquire(&st->src_starved));
        st->telemetry_lines++;
    }
    st->telemetry_frames += (uint64_t)nframes;
#endif

    /* Apply a stream reset requested by the network thread on the audio
     * thread (consumer owns read_frames). */
    if (ull_atomic_exchange_i32(&st->stream_reset_pending, 0)) {
        uint64_t target = ull_atomic_load_u64_acquire(&st->reset_target_write);
        rb_set_read_frames(&st->rb, target);
        st->started = 0;
        st->starving = 0;
        st->src_ready = 0;
        st->loop_state = 0;
        st->loop_z3 = 0.0;
        st->fill_smooth = 0.0;
        st->ratio_ff_valid = 0;
        st->snd_win_count = 0;
        st->snd_win_head = 0;
        ull_atomic_store_u32_release(&st->timing_read,
                                     ull_atomic_load_u32_acquire(&st->timing_write));
        rx_set_src_ratio(st, 1.0);
    }

    if (ull_atomic_load_i32_acquire(&st->stream_suspended)) {
        receiver_zero_outputs(outputs, st->channels, nframes);
        return 0;
    }

    /* Skip frames belonging to audio cycles that were missed by the backend. */
    if (timing && timing->has_timing && timing->skipped_frames > 0 &&
        timing->skipped_frames < 100000000u) {
        size_t skip = (size_t)timing->skipped_frames;
        size_t avail_now = rb_available_read_frames(&st->rb);
        if (skip > avail_now) skip = avail_now;
        if (skip > 0) {
            rb_commit_read_frames(&st->rb, skip);
            ull_atomic_add_u64(&st->skipped_frames, (uint64_t)skip);
        }
    }

    avail = rb_available_read_frames(&st->rb);

    if (!st->started) {
        size_t start_frames = (size_t)st->jitter_target_frames + (size_t)nframes;
        if (st->drift_comp_enabled && st->jitter_target_frames <= nframes) {
            /* Match the tight-cushion margin used by the drift target so
             * boundary phase crossings do not start already short. */
            start_frames += (size_t)(nframes / 8);
        }
        if (avail >= start_frames) {
            rx_prepare_start(st, timing);
        } else {
            receiver_zero_outputs(outputs, st->channels, nframes);
            return 0;
        }
    }

    if (st->drift_comp_enabled) {
        if (!st->src_ready) {
            drift_src_prefill(&st->src);
            drift_src_set_rrfilt(&st->src, 1.0);
            drift_src_set_ratio(&st->src, 1.0);
            st->src_ready = 1;
        }

        /* Drain timing observations produced by the network thread into a
         * fixed-size sender-clock regression window. */
        uint32_t tw = ull_atomic_load_u32_acquire(&st->timing_write);
        uint32_t tr = ull_atomic_load_u32_relaxed(&st->timing_read);
        while (tr != tw) {
            TimingObs o = st->timing_q[tr & (RX_TIMING_Q - 1u)];
            tr++;
            if (st->snd_win_count > 0) {
                int last = (st->snd_win_head + RX_RATE_WIN - 1) % RX_RATE_WIN;
                if (o.frame <= st->snd_win_f[last]) {
                    st->snd_win_head = 0;
                    st->snd_win_count = 0;
                }
            }
            st->snd_win_t[st->snd_win_head] = o.t;
            st->snd_win_f[st->snd_win_head] = o.frame;
            st->snd_win_head = (st->snd_win_head + 1) % RX_RATE_WIN;
            if (st->snd_win_count < RX_RATE_WIN) st->snd_win_count++;
        }
        if (tr != ull_atomic_load_u32_relaxed(&st->timing_read)) {
            ull_atomic_store_u32_release(&st->timing_read, tr);
        }

        double dt_s = st->sample_rate > 0
                          ? (double)nframes / (double)st->sample_rate
                          : 0.002667;

        /* Estimate the sender's clock rate relative to local monotonic time
         * by regressing arrival-time observations.  The slope uncertainty
         * gate rejects jitter-dominated fits until enough history exists. */
        int    sender_ok = 0;
        double sender_rate = 0.0;
        int    n_snd = st->snd_win_count;
        if (n_snd >= 16) {
            int idx0 = (st->snd_win_head + RX_RATE_WIN - n_snd) % RX_RATE_WIN;
            double t0 = st->snd_win_t[idx0];
            double f0 = (double)st->snd_win_f[idx0];
            double st_ = 0.0, sf_ = 0.0, stf = 0.0, sff = 0.0;
            for (int i = 0; i < n_snd; i++) {
                int idx = (idx0 + i) % RX_RATE_WIN;
                double dt = st->snd_win_t[idx] - t0;
                double df = (double)st->snd_win_f[idx] - f0;
                st_ += dt;
                sf_ += df;
                stf += dt * df;
                sff += df * df;
            }
            double varf = sff - sf_ * sf_ / (double)n_snd;
            if (varf > 1.0) {
                double c = (stf - st_ * sf_ / (double)n_snd) / varf; /* s/frame */
                if (c > 1e-7 && c < 1e-3) {
                    double a = (st_ - c * sf_) / (double)n_snd;
                    double sse = 0.0;
                    for (int i = 0; i < n_snd; i++) {
                        int idx = (idx0 + i) % RX_RATE_WIN;
                        double dt = st->snd_win_t[idx] - t0;
                        double df = (double)st->snd_win_f[idx] - f0;
                        double res = dt - (a + c * df);
                        sse += res * res;
                    }
                    double se_c = n_snd > 2
                                      ? sqrt((sse / (double)(n_snd - 2)) / varf)
                                      : 1.0;
                    double rel_unc = se_c / c;
                    sender_rate = 1.0 / c;
                    if (rel_unc < 0.0005) sender_ok = 1;
                }
            }
        }

        double rx_dt_est = 0.0;
        if (st->rx_dt_count >= 8) {
            double sum = 0.0;
            for (int i = 0; i < st->rx_dt_count; i++) sum += st->rx_dt_win[i];
            rx_dt_est = sum / (double)st->rx_dt_count;
        }
        if (sender_ok && rx_dt_est > 0.0 && st->base_ratio > 0.0) {
            double r_out = (double)nframes / rx_dt_est;
            double rff = r_out / (sender_rate * st->base_ratio);
            if (rff > 0.99 && rff < 1.01) {
                if (rff > 1.0020) rff = 1.0020;
                if (rff < 0.9980) rff = 0.9980;
                if (!st->ratio_ff_valid) {
                    st->ratio_ff = rff;
                    st->ratio_ff_valid = 1;
                } else {
                    double aff = 1.0 - exp(-dt_s / 0.5);
                    st->ratio_ff += aff * (rff - st->ratio_ff);
                }
            }
        }

        {
            /* Ring-occupancy delay error (phase-independent for both static
             * and drifting clocks).  The target keeps the configured jitter
             * cushion plus one output block (the steady pre-consume fill),
             * and the resampler's filter distance is accounted for directly
             * in the measured delay/target pair. */
            double target_fill = (double)st->jitter_target_frames + (double)nframes;
            if (st->jitter_target_frames <= nframes) {
                /* Tight one-packet cushion: retain a small extra margin for
                 * arrival-boundary and resampler-lookahead phase crossings. */
                target_fill += 0.125 * (double)nframes;
            }
            if (st->loop_state == 0) {
                st->fill_smooth = (double)avail;
                st->loop_z3 = 0.0;
                st->loop_state = 1;
            } else {
                double alpha = 1.0 - exp(-dt_s / 0.5);
                st->fill_smooth += alpha * ((double)avail - st->fill_smooth);
            }
            double target_delay = target_fill + (double)st->src.hl;
            double measured_delay = st->fill_smooth + drift_src_inpdist(&st->src);
            double e = target_delay - measured_delay;
            if (e > 2000.0) e = 2000.0;
            if (e < -2000.0) e = -2000.0;
            const double kp = 3.0e-6;
            const double ki = 1.0e-7;
            const double rmin = 0.9978;
            const double rmax = 1.0022;
            double ff = st->ratio_ff_valid ? st->ratio_ff : 1.0;
            double u = kp * e + st->loop_z3;
            double rcorr = ff + u;
            int    sat = 0;
            if (rcorr > rmax) { rcorr = rmax; sat = 1; }
            else if (rcorr < rmin) { rcorr = rmin; sat = -1; }
            /* Conditional integration (anti-windup). */
            if (!((sat > 0 && e > 0.0) || (sat < 0 && e < 0.0))) {
                double inew = st->loop_z3 + ki * e * dt_s;
                if (inew > 0.0022) inew = 0.0022;
                if (inew < -0.0022) inew = -0.0022;
                st->loop_z3 = inew;
                u = kp * e + st->loop_z3;
                rcorr = ff + u;
                if (rcorr > rmax) rcorr = rmax;
                if (rcorr < rmin) rcorr = rmin;
            }
            rx_set_src_ratio(st, rcorr);
        }
        drift_src_set_ratio(&st->src, rx_get_src_ratio(st));

        unsigned out_remaining = (unsigned)nframes;
        float   *out_ptr       = st->src_out_f;
        int      starved_now   = 0;
        size_t   consumed_total = 0;
        int      guard = 0;

        while (out_remaining > 0 && guard++ < 4096) {
            size_t avail_now = rb_available_read_frames(&st->rb);
            const int32_t *ring_ptr = NULL;
            size_t peek = 0;
            if (avail_now > 0) peek = rb_peek_read(&st->rb, &ring_ptr);
            if (peek == 0) {
                starved_now = 1;
                const float *inp = NULL;
                unsigned     inc = out_remaining * 2u + (unsigned)drift_src_inpsize(&st->src) + 64u;
                float       *op  = out_ptr;
                unsigned     outc = out_remaining;
                drift_src_process(&st->src, &inp, &inc, &op, &outc);
                out_ptr = op;
                out_remaining = outc;
                if (out_remaining > 0) {
                    /* Should not happen with a large zero input count; ensure
                     * the backend still gets a complete block. */
                    memset(out_ptr, 0, (size_t)out_remaining * (size_t)st->channels * sizeof(float));
                    out_ptr += (size_t)out_remaining * (size_t)st->channels;
                    out_remaining = 0;
                }
                break;
            }
            size_t chunk = peek;
            if (chunk > st->src_in_capacity_frames) chunk = st->src_in_capacity_frames;
            if (chunk == 0) break;

            size_t nsamp = chunk * (size_t)st->channels;
            for (size_t i = 0; i < nsamp; i++) {
                st->src_in_f[i] = (float)((double)ring_ptr[i] / 2147483648.0);
            }

            const float *inp = st->src_in_f;
            unsigned     inc = (unsigned)chunk;
            float       *op  = out_ptr;
            unsigned     outc = out_remaining;
            drift_src_process(&st->src, &inp, &inc, &op, &outc);
            size_t consumed = chunk - (size_t)inc;
            if (consumed > 0) {
                rb_commit_read_frames(&st->rb, consumed);
                consumed_total += consumed;
            }
            out_ptr = op;
            out_remaining = outc;
            if (out_remaining > 0 && consumed == 0) break;
        }

        if (out_remaining > 0) {
            starved_now = 1;
            memset(out_ptr, 0, (size_t)out_remaining * (size_t)st->channels * sizeof(float));
        }

        if (starved_now) {
            if (!st->starving) {
                ull_atomic_add_u64(&st->underruns, 1);
                ull_atomic_add_u64(&st->src_starved, 1);
                st->starving = 1;
            }
            if (consumed_total == 0) {
                /* The queue was completely empty: this is a real outage or
                 * stream discontinuity, not a one-block hiccup.  Re-prime the
                 * configured jitter target before resuming so we do not limp
                 * through repeated underruns. */
                st->started = 0;
                st->src_ready = 0;
                st->loop_state = 0;
                st->loop_z3 = 0.0;
                st->fill_smooth = 0.0;
                st->ratio_ff_valid = 0;
                st->snd_win_count = 0;
                st->snd_win_head = 0;
                ull_atomic_store_u32_release(&st->timing_read,
                                             ull_atomic_load_u32_acquire(&st->timing_write));
                rx_set_src_ratio(st, 1.0);
            }
        } else if (st->starving && consumed_total > 0) {
            st->starving = 0;
        }

        /* Deinterleave float output to planar int32 backend buffers. */
        for (int i = 0; i < nframes; i++) {
            const float *frame = st->src_out_f + (size_t)i * (size_t)st->channels;
            for (int ch = 0; ch < st->channels; ch++) {
                double v = (double)frame[ch] * 2147483648.0;
                if (v > 2147483647.0) v = 2147483647.0;
                if (v < -2147483648.0) v = -2147483648.0;
                outputs[ch][i] = (int32_t)llround(v);
            }
        }
        return 0;
    }

    size_t read = rb_read(&st->rb, outputs, (size_t)nframes);
    if (read < (size_t)nframes) {
        size_t missing = (size_t)nframes - read;
        for (int ch = 0; ch < st->channels; ch++) {
            memset(outputs[ch] + read, 0, missing * sizeof(int32_t));
        }
        ull_atomic_add_u64(&st->underruns, 1);
        st->started = 0;
    }
    return 0;
}

static void receiver_network_loop(ReceiverState *st) {
    rt_raise_thread_priority();
    int expect_fec = st->fec_enabled ? (int)st->cfg->fec_group_size : 0;

    while (app_should_run() && !ull_atomic_load_i32_acquire(&st->stop_requested)) {
        PcmHeader      hdr;
        const uint8_t *payload     = NULL;
        size_t         payload_len = 0;
        double         arrival_s   = 0.0;
        int wr = udp_receiver_wait(&st->rx, 200);
        if (wr < 0) {
            if (!ull_atomic_load_i32_acquire(&st->stop_requested)) {
                ull_atomic_store_i32_release(&st->net_error, 1);
            }
            break;
        }
        if (wr == 0) continue;
        int r = udp_receiver_recv(&st->rx, &hdr, &payload, &payload_len, &arrival_s);
        if (r < 0) {
            ull_atomic_store_i32_release(&st->net_error, 1);
            break;
        }
        if (r <= 0) continue;

        if (hdr.flags & (PCM_FLAG_SUSPEND | PCM_FLAG_TERMINATE)) {
            rx_reset_stream(st);
            if (hdr.flags & PCM_FLAG_SUSPEND) {
                ull_atomic_store_i32_release(&st->stream_suspended, 1);
            } else {
                ull_atomic_store_i32_release(&st->stream_suspended, 0);
            }
            continue;
        }

        if ((int)hdr.fec_group_size != expect_fec ||
            ((hdr.flags & PCM_FLAG_PARITY) && !st->fec_enabled)) {
            ull_atomic_add_i32(&st->config_errors, 1);
            continue;
        }

        ull_atomic_store_i32_release(&st->stream_suspended, 0);

        if ((hdr.flags & PCM_FLAG_TIMED) && !(hdr.flags & PCM_FLAG_PARITY)) {
            rx_push_timing(st, hdr.timestamp, arrival_s, hdr.tx_time_us, hdr.sender_period);
        }

        if (st->fec_enabled) {
            if (hdr.flags & PCM_FLAG_PARITY) ull_atomic_add_u64(&st->fec_parity_rx, 1);
            else ull_atomic_add_u64(&st->fec_data_rx, 1);
            fec_rx_process(&st->fec, hdr.seq, (hdr.flags & PCM_FLAG_PARITY) ? 1 : 0, hdr.num_samples,
                           hdr.timestamp, 1, payload, payload_len, rx_emit_packet, st);
        } else if ((hdr.flags & PCM_FLAG_PARITY) == 0) {
            rx_handle_nonfec_packet(st, hdr.seq, hdr.num_samples, hdr.timestamp, payload, payload_len);
        }
    }
}

#ifdef _WIN32
static DWORD WINAPI receiver_thread_entry(LPVOID arg) {
    receiver_network_loop((ReceiverState *)arg);
    return 0;
}
#else
static void *receiver_thread_entry(void *arg) {
    receiver_network_loop((ReceiverState *)arg);
    return NULL;
}
#endif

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

static int run_receiver(Config *cfg) {
    ReceiverState st;
    memset(&st, 0, sizeof(st));
    st.cfg                = cfg;
    st.channels           = cfg->out_channel_count;
    st.buffer_size        = (int)cfg->buffer_size;
    st.bit_depth          = (int)cfg->bit_depth;
    st.fec_enabled        = cfg->fec_group_size > 0 ? 1 : 0;
    st.drift_comp_enabled = cfg->drift_comp ? 1 : 0;
    st.base_ratio         = 1.0;
    st.buf_min            = (size_t)-1;
    rx_set_src_ratio(&st, 1.0);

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

    {
        unsigned int effective_jitter = cfg->jitter_packets;
        if (cfg->fec_group_size > 0 && effective_jitter < cfg->fec_group_size + 1) {
            effective_jitter = cfg->fec_group_size + 1;
        }
        st.jitter_target_frames = (int)effective_jitter * st.buffer_size;
        if (cfg->drift_comp && st.jitter_target_frames < RX_MIN_SRC_TARGET) {
            st.jitter_target_frames = RX_MIN_SRC_TARGET;
        }
    }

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

    if (st.drift_comp_enabled) {
        int lower_rate = st.sample_rate < 44100 ? 44100 : st.sample_rate;
        int hlen = (int)((6.7 * (double)lower_rate) / (double)(lower_rate - 38000));
        if (hlen < 16) hlen = 16;
        if (hlen > DRIFT_SRC_MAX_HL) hlen = DRIFT_SRC_MAX_HL;
        if (drift_src_init_ex(&st.src, st.channels, st.base_ratio, hlen) != 0) {
            fprintf(stderr, "Failed to init drift resampler\n");
            free(st.unpack_scratch);
            st.audio->vtable->destroy(st.audio);
            free(st.audio);
            rb_destroy(&st.rb);
            return -1;
        }
        size_t need_in = (size_t)ceil((double)st.buffer_size * 1.10) + (size_t)(2 * hlen) + 256u;
        if (need_in < 512u) need_in = 512u;
        st.src_in_capacity_frames = need_in;
        st.src_out_frames = (size_t)st.buffer_size;
        size_t in_floats = need_in * (size_t)st.channels;
        size_t out_floats = st.src_out_frames * (size_t)st.channels;
        st.src_in_f  = (float *)calloc(in_floats ? in_floats : 1, sizeof(float));
        st.src_out_f = (float *)calloc(out_floats ? out_floats : 1, sizeof(float));
        if (!st.src_in_f || !st.src_out_f) {
            fprintf(stderr, "Failed to allocate resampler buffers\n");
            free(st.src_in_f);
            free(st.src_out_f);
            drift_src_destroy(&st.src);
            free(st.unpack_scratch);
            st.audio->vtable->destroy(st.audio);
            free(st.audio);
            rb_destroy(&st.rb);
            return -1;
        }
    }

    if (st.fec_enabled) {
        if (fec_rx_init_dynamic(&st.fec, (int)cfg->fec_group_size, ULLLAS_MTU_PAYLOAD - PCM_HEADER_SIZE) != 0) {
            fprintf(stderr, "Failed to init FEC receiver\n");
            free(st.unpack_scratch);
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
        if (st.fec_enabled) fec_rx_destroy(&st.fec);
        if (st.drift_comp_enabled) {
            free(st.src_in_f);
            free(st.src_out_f);
            drift_src_destroy(&st.src);
        }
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
        if (st.drift_comp_enabled) {
            free(st.src_in_f);
            free(st.src_out_f);
            drift_src_destroy(&st.src);
        }
        udp_receiver_destroy(&st.rx);
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        rb_destroy(&st.rb);
        return -1;
    }

#ifdef _WIN32
    HANDLE rx_thread = CreateThread(NULL, 0, receiver_thread_entry, &st, 0, NULL);
    if (!rx_thread) {
        fprintf(stderr, "Failed to start receiver thread\n");
        st.audio->vtable->stop(st.audio);
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        free(st.unpack_scratch);
        if (st.fec_enabled) fec_rx_destroy(&st.fec);
        if (st.drift_comp_enabled) {
            free(st.src_in_f);
            free(st.src_out_f);
            drift_src_destroy(&st.src);
        }
        udp_receiver_destroy(&st.rx);
        rb_destroy(&st.rb);
        return -1;
    }
#else
    pthread_t rx_thread;
    if (pthread_create(&rx_thread, NULL, receiver_thread_entry, &st) != 0) {
        fprintf(stderr, "Failed to start receiver thread\n");
        st.audio->vtable->stop(st.audio);
        st.audio->vtable->destroy(st.audio);
        free(st.audio);
        free(st.unpack_scratch);
        if (st.fec_enabled) fec_rx_destroy(&st.fec);
        if (st.drift_comp_enabled) {
            free(st.src_in_f);
            free(st.src_out_f);
            drift_src_destroy(&st.src);
        }
        udp_receiver_destroy(&st.rx);
        rb_destroy(&st.rb);
        return -1;
    }
#endif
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
    (void)suite_start_time;
    size_t buf_display = 0;
    int32_t reported_config_errors = 0;
    while (app_should_run() && !st.audio->failed &&
           !ull_atomic_load_i32_acquire(&st.net_error)) {
        sleep_ms(200);
        if (!app_should_run() || st.audio->failed ||
            ull_atomic_load_i32_acquire(&st.net_error))
            break;

        int32_t cerrs = ull_atomic_load_i32_acquire(&st.config_errors);
        if (cerrs != reported_config_errors) {
            reported_config_errors = cerrs;
            fprintf(stderr,
                    "\nRX: rejected %d packet(s) due to FEC configuration mismatch "
                    "(sender/receiver --fec/--buffer must match)\n", (int)cerrs);
        }

        time_t now = time(NULL);
        if (now - last_status >= STATUS_INTERVAL_S) {
            last_status    = now;
            uint64_t recovered = ull_atomic_load_u64_acquire(&st.total_recovered);
            uint64_t lost      = ull_atomic_load_u64_acquire(&st.total_packets_lost);
            size_t   cur_avail = (size_t)ull_atomic_load_u64_acquire(&st.last_avail);
            if (buf_display == 0) buf_display = cur_avail;
            else buf_display = (buf_display * 7 + cur_avail) / 8;
            unsigned buf_disp = (unsigned)buf_display;
            unsigned buf_lo   = (unsigned)cur_avail;
            unsigned buf_hi   = (unsigned)cur_avail;

            if (cfg->verbose) {
                fprintf(stderr,
                        "\rRX: %llu pkts, lost %llu, recovered %llu, dups %llu, reord %llu, drift-ratio %.6f, "
                        "underrun %llu, srcstarve %llu, buf %u (%u-%u) frames, peak %d          \n",
                        (unsigned long long)ull_atomic_load_u64_acquire(&st.total_packets_rx),
                        (unsigned long long)lost, (unsigned long long)recovered,
                        (unsigned long long)ull_atomic_load_u64_acquire(&st.total_dups),
                        (unsigned long long)ull_atomic_load_u64_acquire(&st.total_reorders),
                        rx_get_src_ratio(&st), (unsigned long long)ull_atomic_load_u64_acquire(&st.underruns),
                        (unsigned long long)ull_atomic_load_u64_acquire(&st.src_starved), buf_disp, buf_lo, buf_hi,
                        (int)ull_atomic_load_i32_acquire(&st.peak_level));
            } else {
                fprintf(stderr,
                        "\rRX: %llu pkts, lost %llu, recovered %llu, underrun %llu, srcstarve %llu, buf %u (%u-%u) "
                        "frames          \n",
                        (unsigned long long)ull_atomic_load_u64_acquire(&st.total_packets_rx),
                        (unsigned long long)lost, (unsigned long long)recovered,
                        (unsigned long long)ull_atomic_load_u64_acquire(&st.underruns),
                        (unsigned long long)ull_atomic_load_u64_acquire(&st.src_starved), buf_disp, buf_lo, buf_hi);
            }
#ifdef ULLLAS_TEST_BACKEND
            {
                const char *jsonl = getenv("ULLLAS_TEST_STATS_JSONL");
                if (jsonl && *jsonl) {
                    char line[640];
                    snprintf(line, sizeof(line),
                             "{\"role\":\"receiver\",\"t\":%.3f,\"packets_rx\":%llu,\"lost\":%llu,"
                             "\"recovered\":%llu,\"dups\":%llu,\"reorders\":%llu,\"underruns\":%llu,"
                             "\"src_starved\":%llu,\"buf_disp\":%u,\"buf_min\":%u,\"buf_max\":%u}",
                             difftime(now, suite_start_time),
                             (unsigned long long)ull_atomic_load_u64_acquire(&st.total_packets_rx),
                             (unsigned long long)lost, (unsigned long long)recovered,
                             (unsigned long long)ull_atomic_load_u64_acquire(&st.total_dups),
                             (unsigned long long)ull_atomic_load_u64_acquire(&st.total_reorders),
                             (unsigned long long)ull_atomic_load_u64_acquire(&st.underruns),
                             (unsigned long long)ull_atomic_load_u64_acquire(&st.src_starved),
                             buf_disp, buf_lo, buf_hi);
                    test_stats_append(jsonl, line);
                }
            }
#endif
        }
    }

    fprintf(stderr, "\nShutting down receiver...\n");
    ull_atomic_store_i32_release(&st.stop_requested, 1);
    udp_receiver_wake(&st.rx);
#ifdef _WIN32
    if (rx_thread) {
        WaitForSingleObject(rx_thread, 5000);
        CloseHandle(rx_thread);
    }
#else
    pthread_join(rx_thread, NULL);
#endif
    if (st.fec_enabled) {
        fec_rx_flush(&st.fec, rx_emit_packet, &st);
    }
    st.audio->vtable->stop(st.audio);

#ifdef ULLLAS_TEST_BACKEND
    if (st.telemetry) {
        fflush(st.telemetry);
        fclose(st.telemetry);
        st.telemetry = NULL;
    }
    {
        const char *stats_path = getenv("ULLLAS_TEST_STATS");
        if (stats_path && *stats_path) {
            char json[768];
            unsigned long long buf_lo = st.buf_min == (size_t)-1 ? 0 : (unsigned long long)st.buf_min;
            snprintf(json, sizeof(json),
                     "{\"role\":\"receiver\",\"channels\":%d,\"sample_rate\":%d,\"bit_depth\":%d,\"buffer\":%d,"
                     "\"jitter\":%u,\"plc\":%d,\"fec\":%u,\"drift_comp\":%d,\"packets_rx\":%llu,"
                     "\"packets_lost\":%llu,\"dups\":%llu,\"reorders\":%llu,\"recovered\":%llu,"
                     "\"underruns\":%llu,\"src_starved\":%llu,\"frames_rx\":%llu,\"fec_data_rx\":%llu,"
                     "\"fec_parity_rx\":%llu,\"buf_min\":%llu,\"buf_max\":%llu,\"dropped_frames\":%llu,"
                     "\"skipped_frames\":%llu,\"config_errors\":%d}",
                     st.channels, st.sample_rate, st.bit_depth, st.buffer_size, cfg->jitter_packets,
                     cfg->plc ? 1 : 0, cfg->fec_group_size, cfg->drift_comp ? 1 : 0,
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.total_packets_rx),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.total_packets_lost),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.total_dups),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.total_reorders),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.total_recovered),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.underruns),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.src_starved),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.total_frames_rx),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.fec_data_rx),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.fec_parity_rx),
                     buf_lo, (unsigned long long)st.buf_max,
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.dropped_frames),
                     (unsigned long long)ull_atomic_load_u64_acquire(&st.skipped_frames),
                     (int)ull_atomic_load_i32_acquire(&st.config_errors));
            test_stats_write(stats_path, json);
        }
    }
#endif

    if (st.fec_enabled) fec_rx_destroy(&st.fec);
    int failed = st.audio->failed || ull_atomic_load_i32_acquire(&st.net_error);
    st.audio->vtable->destroy(st.audio);
    free(st.audio);
    udp_receiver_destroy(&st.rx);
    free(st.unpack_scratch);
    if (st.drift_comp_enabled) {
        free(st.src_in_f);
        free(st.src_out_f);
        drift_src_destroy(&st.src);
    }
    rb_destroy(&st.rb);
    return failed ? 1 : 0;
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
