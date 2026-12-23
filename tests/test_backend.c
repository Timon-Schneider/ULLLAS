/*
 * Headless "null" audio backend for the ULLLAS test suite.
 *
 * It implements the normal AudioBackend vtable but instead of talking to a
 * sound card it:
 *   - feeds the sender from a WAV file (or a deterministic multi-tone signal)
 *   - records the receiver's output to a WAV file
 *   - calls the audio callback at the configured buffer/sample-rate cadence
 *
 * This means the real main.c sender/receiver loops, UDP code, jitter buffer,
 * PLC, FEC and drift SRC all run unchanged on headless CI machines.
 *
 * Configuration is via environment variables so the production CLI and the
 * wire protocol stay unchanged:
 *   ULLLAS_TEST_WAV_IN       input WAV (16/24/32-bit PCM or float32/64)
 *   ULLLAS_TEST_WAV_OUT      output WAV (32-bit PCM)
 *   ULLLAS_TEST_DURATION     seconds before the backend asks main() to stop
 *   ULLLAS_TEST_TX_CLOCK_PPM sender clock error (positive = faster)
 *   ULLLAS_TEST_RX_CLOCK_PPM receiver clock error (positive = faster)
 *   ULLLAS_TEST_CLOCK_PPM    fallback for both roles
 *   ULLLAS_TEST_CLOCK_RAMP_PPM_PER_S  gradual clock change (temperature drift)
 *   ULLLAS_TEST_TX_CLOCK_RAMP_PPM_PER_S / RX_*  role-specific clock ramp
 *   ULLLAS_TEST_AUDIO_STATS  actual callback/frame/clock summary JSON
 *   ULLLAS_TEST_MARKER_EVERY_MS  inject a click every N ms (latency probe)
 *   ULLLAS_TEST_MARKER_EVENTS    sender click wall-clock event log
 *   ULLLAS_TEST_JITTER_MS    extra callback delay added with probability ...
 *   ULLLAS_TEST_JITTER_PROB  ... this probability per callback (0..1)
 *   ULLLAS_TEST_CALLBACK_BURST  run N callbacks back-to-back every N periods
 *                            (software ASIO engines with a larger inner buffer)
 *   ULLLAS_TEST_RESTART_AT   seconds until the backend asks once for a re-init
 *                            (ASIO reset request, JACK server restart)
 *   ULLLAS_TEST_RX_TIMESTAMP_JITTER_MS/PROB  deterministic timestamp jitter
 *   ULLLAS_TEST_SEED         deterministic jitter seed
 *   ULLLAS_TEST_VERBOSE      print one JSON summary line at finish
 */

#include "atomics.h"
#include "audio.h"
#include "ringbuffer.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <mmsystem.h>
typedef HANDLE test_thread_t;
#else
#include <pthread.h>
#include <sched.h>
#include <time.h>
#include <unistd.h>
#if defined(__APPLE__)
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#include <pthread/qos.h>
#else
#include <sys/resource.h>
#endif
typedef pthread_t test_thread_t;
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define TEST_MAX_CHANNELS 16

/* The callback thread stands in for a sound card and must never wait for a
 * disk: that would be a dropout made by the test itself.  It only fills these
 * buffers, writer_thread() does the file I/O. */
#define RECORD_FRAMES  (1u << 18) /* 5 s at 48 kHz */
#define MARKER_EVENTS  1024u
static RingBuffer g_record;
static struct {
    uint64_t index, frame;
    double   wall;
} g_marker[MARKER_EVENTS];
static uint64_t g_markers_in, g_markers_out;
static uint64_t g_record_lost;

typedef struct {
    int      channels;
    int      sample_rate;
    int      bits;
    int      is_float;
    int64_t  frames;
    int32_t *data; /* interleaved, requested channel count */
} TestWav;

typedef struct {
    AudioBackend ab;

    int is_sender;
    int channels;
    int sample_rate;
    int buffer_size;
    int num_in;
    int num_out;
    int in_map[TEST_MAX_CHANNELS];       /* stream channel -> input WAV channel */
    int out_map[TEST_MAX_CHANNELS];      /* stream channel -> output WAV channel */
    int out_map_inv[TEST_MAX_CHANNELS];  /* output WAV channel -> stream channel */
    int out_wav_channels;                /* physical output channels recorded */

    audio_callback_t callback;
    void            *userdata;

    /* Input (sender). */
    TestWav  wav;
    int      have_wav;
    int64_t  in_pos;

    /* Output (receiver). */
    FILE    *out_file;
    long     out_data_size_pos;
    uint64_t out_frames;
    uint64_t out_bytes;

    /* Callback scratch. */
    int32_t  *in_scratch;   /* num_in * buffer_size */
    int32_t  *out_scratch;  /* num_out * buffer_size */
    int32_t **in_planar;
    int32_t **out_planar;
    int32_t  *interleaved;

    /* Thread + pacing. */
    test_thread_t thread;
    int           thread_valid;
    test_thread_t writer;
    int           writer_valid;
    int           writer_stop;
    volatile int  running;
    volatile int  finished;
    double        duration;
    double        period;
    double        clock_scale;
    double        clock_ppm;
    double        clock_ramp_ppm_per_s;
    double        wall_start;
    double        wall_end;
    double        jitter_ms;
    double        jitter_prob;
    unsigned int  rng;
    int           burst;
    double        restart_at;
    double        start_time;
    double        next_time;

    uint64_t callbacks;
    uint64_t late_callbacks;
    uint64_t input_underruns;
    uint64_t jitter_events;
    double   late_total_s;
    double   late_max_s;
    double   busy_total_s;
    double   busy_max_s;

    /* Latency markers (sender only). */
    uint64_t marker_interval_frames;
    uint64_t next_marker_frame;
    uint64_t marker_count;
    FILE    *marker_events;
} TestBackend;

static volatile int g_test_done = 0;
static int          g_restart_done = 0; /* the simulated reset happens once per process */

int test_backend_should_stop(void) {
    return g_test_done;
}

/* Deterministic injected timestamp jitter for the receiver clock-rate
 * estimator.  This models uneven OS scheduling of audio callbacks without
 * changing the simulated audio-block cadence itself. */
static int          g_ts_jitter_ready = 0;
static double       g_ts_jitter_ms = 0.0;
static double       g_ts_jitter_prob = 0.0;
static unsigned int g_ts_jitter_rng = 0x13579BDFu;

double test_backend_rx_timestamp(double now) {
    if (!g_ts_jitter_ready) {
        g_ts_jitter_ready = 1;
        const char *ms = getenv("ULLLAS_TEST_RX_TIMESTAMP_JITTER_MS");
        const char *pr = getenv("ULLLAS_TEST_RX_TIMESTAMP_JITTER_PROB");
        g_ts_jitter_ms   = ms && *ms ? atof(ms) : 0.0;
        g_ts_jitter_prob = pr && *pr ? atof(pr) : 0.0;
        if (g_ts_jitter_prob < 0.0) g_ts_jitter_prob = 0.0;
        if (g_ts_jitter_prob > 1.0) g_ts_jitter_prob = 1.0;
        if (g_ts_jitter_ms < 0.0) g_ts_jitter_ms = 0.0;
    }
    if (g_ts_jitter_prob <= 0.0 || g_ts_jitter_ms <= 0.0) return now;
    g_ts_jitter_rng = g_ts_jitter_rng * 1664525u + 1013904223u;
    double r = (double)(g_ts_jitter_rng & 0xFFFFFFu) / (double)0x1000000u;
    if (r < g_ts_jitter_prob) return now + g_ts_jitter_ms / 1000.0;
    return now;
}

/* ---------------------------------------------------------------------- */
/* Small platform helpers                                                 */
/* ---------------------------------------------------------------------- */

static double now_seconds(void) {
#ifdef _WIN32
    static LARGE_INTEGER freq;
    static int           have_freq = 0;
    if (!have_freq) {
        QueryPerformanceFrequency(&freq);
        have_freq = 1;
    }
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)freq.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
#endif
}

double test_backend_now_seconds(void) {
    return now_seconds();
}

#if defined(__APPLE__)
/* mach_wait_until() takes absolute mach ticks; unlike nanosleep() it is not
 * routed through the Unix interval timer, which can coalesce short sleeps on
 * hosted macOS runners. */
static uint64_t seconds_to_mach_ticks(double seconds) {
    static double ticks_per_second = 0.0;
    if (ticks_per_second <= 0.0) {
        mach_timebase_info_data_t timebase;
        if (mach_timebase_info(&timebase) == KERN_SUCCESS && timebase.numer != 0) {
            ticks_per_second = 1e9 * (double)timebase.denom / (double)timebase.numer;
        } else {
            ticks_per_second = 1e9;
        }
    }
    if (seconds <= 0.0) return 0;
    return (uint64_t)(seconds * ticks_per_second);
}
#endif

#ifdef _WIN32
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
/* Sub-millisecond sleep. Spinning through every 2.7 ms period instead would
 * occupy two cores per scenario at time-critical priority and starve the
 * network emulators of scenarios running in parallel. */
static int precise_sleep(double seconds) {
    static HANDLE timer = NULL; /* only used by the backend thread */
    static int    tried = 0;
    if (!tried) {
        tried = 1;
        timer = CreateWaitableTimerExW(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    }
    LARGE_INTEGER due;
    due.QuadPart = -(LONGLONG)(seconds * 1e7);
    if (!timer || !SetWaitableTimer(timer, &due, 0, NULL, NULL, FALSE)) return 0;
    return WaitForSingleObject(timer, INFINITE) == WAIT_OBJECT_0;
}
#endif

static void sleep_until(double deadline) {
    for (;;) {
        double remaining = deadline - now_seconds();
        if (remaining <= 0.0) return;
#ifdef _WIN32
        if (remaining > 0.0008 && precise_sleep(remaining - 0.0006)) continue;
        if (remaining > 0.003) {
            Sleep((DWORD)((remaining - 0.001) * 1000.0));
        } else if (remaining > 0.0002) {
            Sleep(0);
        } else {
            YieldProcessor();
        }
#elif defined(__APPLE__)
        if (remaining > 0.0005) {
            uint64_t wait_ticks = seconds_to_mach_ticks(remaining - 0.0005);
            if (wait_ticks > 0) {
                (void)mach_wait_until(mach_absolute_time() + wait_ticks);
            }
        }
        /* Busy-wait the final half millisecond so a 64/128 frame callback is
         * not rounded to the OS scheduler tick. */
#else
        if (remaining > 0.003) {
            struct timespec ts;
            ts.tv_sec  = (time_t)(remaining - 0.001);
            ts.tv_nsec = (long)(((remaining - 0.001) - (double)ts.tv_sec) * 1e9);
            nanosleep(&ts, NULL);
        } else if (remaining > 0.0002) {
            sched_yield();
        } else {
            /* Busy-wait the last fraction of a millisecond so a 64/128 frame
             * callback is not rounded to the OS scheduler tick. */
        }
#endif
    }
}

/* ---------------------------------------------------------------------- */
/* WAV input                                                              */
/* ---------------------------------------------------------------------- */

static uint16_t rd_u16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_u32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t clamp_i32(double v) {
    if (v > 2147483647.0) return 2147483647;
    if (v < -2147483648.0) return (int32_t)-2147483647 - 1;
    return (int32_t)llround(v);
}

static void wav_free(TestWav *w) {
    free(w->data);
    memset(w, 0, sizeof(*w));
}

static int wav_load(const char *path, int want_channels, const int *channel_map, int want_rate, TestWav *out) {
    memset(out, 0, sizeof(*out));

    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "test backend: cannot open input WAV '%s'\n", path);
        return -1;
    }
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return -1;
    }
    long sz = ftell(f);
    if (sz < 44) {
        fclose(f);
        fprintf(stderr, "test backend: input WAV too small\n");
        return -1;
    }
    rewind(f);
    uint8_t *buf = (uint8_t *)malloc((size_t)sz);
    if (!buf) {
        fclose(f);
        return -1;
    }
    if (fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
        free(buf);
        fclose(f);
        return -1;
    }
    fclose(f);

    if (memcmp(buf, "RIFF", 4) != 0 || memcmp(buf + 8, "WAVE", 4) != 0) {
        free(buf);
        fprintf(stderr, "test backend: '%s' is not a RIFF/WAVE file\n", path);
        return -1;
    }

    int      file_ch = 0, file_rate = 0, bits = 0, is_float = 0;
    const uint8_t *data = NULL;
    size_t   data_len   = 0;

    size_t pos = 12;
    while (pos + 8 <= (size_t)sz) {
        const uint8_t *id  = buf + pos;
        uint32_t       len = rd_u32(buf + pos + 4);
        pos += 8;
        if (len > (uint32_t)((size_t)sz - pos)) len = (uint32_t)((size_t)sz - pos);

        if (memcmp(id, "fmt ", 4) == 0 && len >= 16) {
            const uint8_t *p = buf + pos;
            int format = rd_u16(p);
            file_ch    = rd_u16(p + 2);
            file_rate  = (int)rd_u32(p + 4);
            bits       = rd_u16(p + 14);
            if (format == 0xFFFE && len >= 40) {
                format = rd_u16(p + 24); /* first two bytes of the SubFormat GUID */
            }
            if (format == 1) {
                is_float = 0;
            } else if (format == 3) {
                is_float = 1;
            } else {
                fprintf(stderr, "test backend: unsupported WAV format %d\n", format);
                free(buf);
                return -1;
            }
        } else if (memcmp(id, "data", 4) == 0) {
            data     = buf + pos;
            data_len = len;
        }
        pos += len + (len & 1u);
    }

    if (!data || file_ch < 1 || file_rate < 1) {
        free(buf);
        fprintf(stderr, "test backend: WAV is missing fmt/data chunks\n");
        return -1;
    }
    for (int i = 0; i < want_channels; i++) {
        int physical = channel_map ? channel_map[i] : i;
        if (physical < 0 || physical >= file_ch) {
            free(buf);
            fprintf(stderr, "test backend: WAV has %d channels, channel map needs %d\n", file_ch,
                    physical + 1);
            return -1;
        }
    }
    if (file_rate != want_rate) {
        free(buf);
        fprintf(stderr, "test backend: WAV rate %d != requested %d\n", file_rate, want_rate);
        return -1;
    }
    if (!((bits == 16) || (bits == 24) || (bits == 32) ||
          (is_float && bits == 64))) {
        free(buf);
        fprintf(stderr, "test backend: unsupported WAV bit depth %d\n", bits);
        return -1;
    }

    size_t bytes_per  = (size_t)(bits / 8);
    size_t frame_size = bytes_per * (size_t)file_ch;
    size_t frames     = frame_size ? data_len / frame_size : 0;
    if (frames == 0) {
        free(buf);
        fprintf(stderr, "test backend: input WAV has no frames\n");
        return -1;
    }

    int32_t *conv = (int32_t *)malloc(frames * (size_t)file_ch * sizeof(int32_t));
    if (!conv) {
        free(buf);
        return -1;
    }

    for (size_t i = 0; i < frames; i++) {
        const uint8_t *fp = data + i * frame_size;
        for (int ch = 0; ch < file_ch; ch++) {
            const uint8_t *sp = fp + (size_t)ch * bytes_per;
            int32_t        v;
            if (is_float) {
                double d;
                if (bits == 32) {
                    uint32_t u = rd_u32(sp);
                    float    fl;
                    memcpy(&fl, &u, sizeof(fl));
                    d = (double)fl;
                } else {
                    uint64_t u = (uint64_t)rd_u32(sp) | ((uint64_t)rd_u32(sp + 4) << 32);
                    double   dd;
                    memcpy(&dd, &u, sizeof(dd));
                    d = dd;
                }
                v = clamp_i32(d * 2147483648.0);
            } else if (bits == 16) {
                int16_t s = (int16_t)rd_u16(sp);
                v         = (int32_t)((uint32_t)(int32_t)s << 16);
            } else if (bits == 24) {
                uint32_t u = (uint32_t)sp[0] | ((uint32_t)sp[1] << 8) | ((uint32_t)sp[2] << 16);
                if (u & 0x800000u) u |= 0xFF000000u;
                v = (int32_t)(u << 8);
            } else {
                v = (int32_t)rd_u32(sp);
            }
            conv[i * (size_t)file_ch + ch] = v;
        }
    }

    free(buf);
    out->channels    = file_ch;
    out->sample_rate = file_rate;
    out->bits        = bits;
    out->is_float    = is_float;
    out->frames      = (int64_t)frames;
    out->data        = conv;
    return 0;
}

/* ---------------------------------------------------------------------- */
/* WAV output                                                             */
/* ---------------------------------------------------------------------- */

static void wr_u16(FILE *f, uint16_t v) {
    uint8_t b[2] = {(uint8_t)v, (uint8_t)(v >> 8)};
    fwrite(b, 1, 2, f);
}

static void wr_u32(FILE *f, uint32_t v) {
    uint8_t b[4] = {(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    fwrite(b, 1, 4, f);
}

static int wav_out_open(TestBackend *tb, const char *path) {
    FILE *f = fopen(path, "wb");
    if (!f) {
        fprintf(stderr, "test backend: cannot create output WAV '%s'\n", path);
        return -1;
    }
    int      out_ch      = tb->out_wav_channels > 0 ? tb->out_wav_channels : tb->num_out;
    uint32_t byte_rate   = (uint32_t)tb->sample_rate * (uint32_t)out_ch * 4u;
    uint16_t block_align = (uint16_t)(out_ch * 4);

    if (rb_init(&g_record, RECORD_FRAMES, out_ch) != 0) {
        fclose(f);
        return -1;
    }
    /* Touch the memory now, not in the callback. */
    memset(g_record.buffer, 0, g_record.frame_count * (size_t)out_ch * sizeof(int32_t));

    fwrite("RIFF", 1, 4, f);
    wr_u32(f, 0); /* patched at close */
    fwrite("WAVEfmt ", 1, 8, f);
    wr_u32(f, 16);
    wr_u16(f, 1); /* PCM */
    wr_u16(f, (uint16_t)out_ch);
    wr_u32(f, (uint32_t)tb->sample_rate);
    wr_u32(f, byte_rate);
    wr_u16(f, block_align);
    wr_u16(f, 32);
    fwrite("data", 1, 4, f);
    wr_u32(f, 0); /* patched at close */

    tb->out_file           = f;
    tb->out_data_size_pos  = 40;
    tb->out_frames         = 0;
    tb->out_bytes          = 0;
    return 0;
}

static void wav_out_close(TestBackend *tb) {
    if (!tb->out_file) return;
    FILE *f = tb->out_file;
    uint32_t data_bytes = (uint32_t)(tb->out_bytes > 0xFFFFFFFFull ? 0xFFFFFFFFull : tb->out_bytes);
    uint32_t riff_bytes = data_bytes + 36u;
    fseek(f, 4, SEEK_SET);
    wr_u32(f, riff_bytes);
    fseek(f, tb->out_data_size_pos, SEEK_SET);
    wr_u32(f, data_bytes);
    fclose(f);
    tb->out_file = NULL;
    rb_destroy(&g_record);
    if (g_record_lost) fprintf(stderr, "test backend: %llu recorded frames lost\n", (unsigned long long)g_record_lost);
}

/* ---------------------------------------------------------------------- */
/* Signal generation                                                      */
/* ---------------------------------------------------------------------- */

static int32_t test_tone(int channel, int64_t frame, int sample_rate) {
    double t    = (double)frame / (double)sample_rate;
    double freq = 997.0 + 211.0 * (double)channel;
    double fade = 0.010; /* 10 ms fade-in avoids a start click */
    double env  = 1.0;
    if (t < fade) env = t / fade;
    double amp = 0.25 * 2147483647.0;
    return clamp_i32(sin(2.0 * M_PI * freq * t) * amp * env);
}

/* ---------------------------------------------------------------------- */
/* Backend thread                                                         */
/* ---------------------------------------------------------------------- */

static void fill_inputs(TestBackend *tb, int nframes) {
    for (int i = 0; i < nframes; i++) {
        int64_t frame = tb->in_pos + i;
        int     click = 0;
        if (tb->marker_interval_frames && (uint64_t)frame == tb->next_marker_frame) {
            click = 1;
            uint64_t in = g_markers_in;
            if (tb->marker_events && in - ATOMIC_LOAD_ACQ(&g_markers_out) < MARKER_EVENTS) {
                g_marker[in % MARKER_EVENTS].index = tb->marker_count;
                g_marker[in % MARKER_EVENTS].frame = tb->next_marker_frame;
                g_marker[in % MARKER_EVENTS].wall  = now_seconds();
                ATOMIC_STORE_REL(&g_markers_in, in + 1u);
            }
            tb->marker_count++;
            tb->next_marker_frame += tb->marker_interval_frames;
        }
        for (int ch = 0; ch < tb->num_in; ch++) {
            int32_t v = 0;
            if (tb->have_wav) {
                if (frame < tb->wav.frames) {
                    int physical = tb->in_map[ch];
                    v = tb->wav.data[frame * (int64_t)tb->wav.channels + physical];
                } else {
                    tb->input_underruns++;
                }
            } else {
                v = test_tone(ch, frame, tb->sample_rate);
            }
            if (click) {
                int64_t nv = (int64_t)v + (int64_t)(0.45 * 2147483647.0);
                if (nv > 2147483647LL) nv = 2147483647LL;
                v = (int32_t)nv;
            }
            tb->in_planar[ch][i] = v;
        }
    }
    tb->in_pos += nframes;
}

static void write_outputs(TestBackend *tb, int nframes) {
    if (!tb->out_file || tb->num_out <= 0) return;
    int out_ch = tb->out_wav_channels > 0 ? tb->out_wav_channels : tb->num_out;
    for (int i = 0; i < nframes; i++) {
        for (int ch = 0; ch < out_ch; ch++) {
            int src = ch < TEST_MAX_CHANNELS ? tb->out_map_inv[ch] : -1;
            tb->interleaved[(size_t)i * (size_t)out_ch + (size_t)ch] =
                (src >= 0 && src < tb->num_out) ? tb->out_planar[src][i] : 0;
        }
    }
    size_t taken = rb_write_interleaved(&g_record, tb->interleaved, (size_t)nframes);
    tb->out_frames += (uint64_t)taken;
    g_record_lost += (uint64_t)nframes - (uint64_t)taken;
}

/* Everything the callback thread has handed over so far. */
static void write_files(TestBackend *tb) {
    static int32_t block[4096 * TEST_MAX_CHANNELS];
    size_t         n;
    while (tb->out_file && (n = rb_read_interleaved(&g_record, block, 4096)) > 0) {
        tb->out_bytes += (uint64_t)fwrite(block, sizeof(int32_t), n * (size_t)g_record.channels, tb->out_file) *
                         sizeof(int32_t);
    }
    uint64_t out = g_markers_out, in = ATOMIC_LOAD_ACQ(&g_markers_in);
    if (!tb->marker_events || out == in) return;
    for (; out != in; out++) {
        fprintf(tb->marker_events,
                "{\"role\":\"sender\",\"event\":\"marker\",\"index\":%llu,\"frame\":%llu,\"t_wall\":%.6f}\n",
                (unsigned long long)g_marker[out % MARKER_EVENTS].index,
                (unsigned long long)g_marker[out % MARKER_EVENTS].frame, g_marker[out % MARKER_EVENTS].wall);
    }
    fflush(tb->marker_events);
    ATOMIC_STORE_REL(&g_markers_out, out);
}

static void writer_thread(TestBackend *tb) {
    while (!ATOMIC_LOAD_INT(&tb->writer_stop)) {
        write_files(tb);
#ifdef _WIN32
        Sleep(20);
#else
        usleep(20000);
#endif
    }
    write_files(tb);
}

static unsigned int rng_next(TestBackend *tb) {
    tb->rng = tb->rng * 1664525u + 1013904223u;
    return tb->rng;
}

static void raise_test_thread_priority(TestBackend *tb) {
#ifdef _WIN32
    (void)tb;
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
#elif defined(__APPLE__)
    /* QoS first: it works without privileges and remains in effect even when
     * the kernel accepts the real-time policy but the hosted runner cannot
     * honour it. */
    (void)pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    mach_timebase_info_data_t timebase;
    if (mach_timebase_info(&timebase) != KERN_SUCCESS) return;
    double ns_to_abs = (double)timebase.denom / (double)timebase.numer;
    struct thread_time_constraint_policy policy;
    policy.period      = (uint32_t)(tb->period * 1e9 * ns_to_abs);
    policy.computation = (uint32_t)(0.0005e9 * ns_to_abs);
    policy.constraint  = policy.period;
    policy.preemptible = 1;
    (void)thread_policy_set(mach_thread_self(), THREAD_TIME_CONSTRAINT_POLICY,
                            (thread_policy_t)&policy,
                            THREAD_TIME_CONSTRAINT_POLICY_COUNT);
#else
    struct sched_param param;
    memset(&param, 0, sizeof(param));
    int policy = SCHED_FIFO;
    int maxp   = sched_get_priority_max(policy);
    int minp   = sched_get_priority_min(policy);
    param.sched_priority = minp + (maxp - minp) * 3 / 4;
    if (pthread_setschedparam(pthread_self(), policy, &param) != 0) {
        /* No CAP_SYS_NICE: a nicer-than-normal priority still helps when the
         * runner is busy. Ignore failure; this is only the test harness. */
        setpriority(PRIO_PROCESS, 0, -10);
    }
#endif
}

static void backend_thread(TestBackend *tb) {
    raise_test_thread_priority(tb);
    tb->wall_start = now_seconds();
    tb->start_time = tb->wall_start;
    tb->next_time  = tb->start_time;

    while (tb->running) {
        sleep_until(tb->next_time);

        double now = now_seconds();
        double elapsed = now - tb->wall_start;
        double scale = tb->clock_scale + tb->clock_ramp_ppm_per_s * elapsed * 1e-6;
        if (scale < 0.5) scale = 0.5;
        if (scale > 1.5) scale = 1.5;
        double lateness = now - tb->next_time;
        if (lateness > 0.0) {
            tb->late_total_s += lateness;
            if (lateness > tb->late_max_s) tb->late_max_s = lateness;
        }
        if (lateness > tb->period * 2.0) {
            tb->late_callbacks++;
            /* A stalled hosted runner must not trigger a catch-up burst:
             * running several callbacks back-to-back drains the receiver's
             * jitter buffer faster than the network can refill it and shows
             * up as a false dropout.  Re-anchor to wall time instead. */
            tb->next_time = now;
        }

        double work_start = now_seconds();
        int nframes = tb->buffer_size;
        if (tb->num_in > 0) fill_inputs(tb, nframes);
        if (tb->num_out > 0) {
            for (int ch = 0; ch < tb->num_out; ch++) {
                memset(tb->out_planar[ch], 0, (size_t)nframes * sizeof(int32_t));
            }
        }

        if (tb->callback) {
            tb->callback(tb->num_in > 0 ? (const int32_t *const *)tb->in_planar : NULL,
                         tb->num_out > 0 ? tb->out_planar : NULL, nframes, tb->userdata);
        }
        if (tb->num_out > 0) write_outputs(tb, nframes);
        double work = now_seconds() - work_start;
        tb->busy_total_s += work;
        if (work > tb->busy_max_s) tb->busy_max_s = work;
        tb->callbacks++;

        if (tb->burst <= 1 || tb->callbacks % (uint64_t)tb->burst == 0)
            tb->next_time += tb->period * scale * (tb->burst > 1 ? tb->burst : 1);

        if (tb->restart_at > 0.0 && now - tb->start_time >= tb->restart_at) {
            tb->restart_at = 0.0;
            g_restart_done = 1;
            tb->ab.needs_restart = 1;
        }

        if (tb->jitter_prob > 0.0 && tb->jitter_ms > 0.0) {
            double r = (double)(rng_next(tb) & 0xFFFFFFu) / (double)0x1000000u;
            if (r < tb->jitter_prob) {
                tb->next_time += tb->jitter_ms / 1000.0;
                tb->jitter_events++;
            }
        }

        if (tb->duration > 0.0 && now - tb->start_time >= tb->duration) break;
    }

    tb->wall_end = now_seconds();
    tb->running  = 0;
    tb->finished = 1;
    if (!tb->ab.needs_restart) g_test_done = 1; /* else main() is about to re-init us */
}

#ifdef _WIN32
static DWORD WINAPI backend_thread_entry(LPVOID arg) {
    backend_thread((TestBackend *)arg);
    return 0;
}
static DWORD WINAPI writer_thread_entry(LPVOID arg) {
    writer_thread((TestBackend *)arg);
    return 0;
}
#else
static void *backend_thread_entry(void *arg) {
    backend_thread((TestBackend *)arg);
    return NULL;
}
static void *writer_thread_entry(void *arg) {
    writer_thread((TestBackend *)arg);
    return NULL;
}
#endif

/* ---------------------------------------------------------------------- */
/* AudioBackend vtable                                                    */
/* ---------------------------------------------------------------------- */

static int test_init(AudioBackend *ab, const char *device_name, unsigned int sample_rate, int num_in_ch,
                     int num_out_ch, const int *in_channel_map, const int *out_channel_map,
                     int buffer_size, audio_callback_t cb, void *userdata) {
    (void)device_name;
    TestBackend *tb = (TestBackend *)ab;
    memset(&tb->wav, 0, sizeof(tb->wav));

    tb->is_sender   = num_in_ch > 0;
    tb->channels    = tb->is_sender ? num_in_ch : num_out_ch;
    tb->num_in      = num_in_ch;
    tb->num_out     = num_out_ch;
    tb->sample_rate = (int)sample_rate;
    tb->buffer_size = buffer_size;
    tb->callback    = cb;
    tb->userdata    = userdata;
    tb->period      = (double)buffer_size / (double)sample_rate;

    for (int i = 0; i < TEST_MAX_CHANNELS; i++) {
        tb->in_map[i]      = i;
        tb->out_map[i]     = i;
        tb->out_map_inv[i] = -1;
    }
    for (int i = 0; i < num_in_ch && i < TEST_MAX_CHANNELS; i++) {
        int v = in_channel_map ? in_channel_map[i] : i;
        if (v < 0 || v >= TEST_MAX_CHANNELS) return -1;
        tb->in_map[i] = v;
    }
    int max_out_phys = -1;
    for (int i = 0; i < num_out_ch && i < TEST_MAX_CHANNELS; i++) {
        int v = out_channel_map ? out_channel_map[i] : i;
        if (v < 0 || v >= TEST_MAX_CHANNELS) return -1;
        tb->out_map[i] = v;
        if (v > max_out_phys) max_out_phys = v;
    }
    for (int i = 0; i < num_out_ch && i < TEST_MAX_CHANNELS; i++) {
        if (tb->out_map_inv[tb->out_map[i]] != -1) return -1; /* duplicate physical output */
        tb->out_map_inv[tb->out_map[i]] = i;
    }
    tb->out_wav_channels = num_out_ch > 0 ? max_out_phys + 1 : 0;

    if (tb->channels < 1 || tb->channels > TEST_MAX_CHANNELS) {
        fprintf(stderr, "test backend: bad channel count %d\n", tb->channels);
        return -1;
    }

    const char *dur = getenv("ULLLAS_TEST_DURATION");
    tb->duration    = dur && *dur ? atof(dur) : 0.0;
    if (tb->duration < 0.0) tb->duration = 0.0;

    const char *ppm = getenv(tb->is_sender ? "ULLLAS_TEST_TX_CLOCK_PPM"
                                           : "ULLLAS_TEST_RX_CLOCK_PPM");
    if (!ppm || !*ppm) ppm = getenv("ULLLAS_TEST_CLOCK_PPM");
    tb->clock_ppm   = ppm && *ppm ? atof(ppm) : 0.0;
    /* Positive means the converter's sample clock runs fast.  A fast clock
     * has a shorter callback period. */
    tb->clock_scale = 1.0 - tb->clock_ppm * 1e-6;
    if (tb->clock_scale < 0.5) tb->clock_scale = 0.5;
    if (tb->clock_scale > 1.5) tb->clock_scale = 1.5;
    const char *ramp = getenv(tb->is_sender ? "ULLLAS_TEST_TX_CLOCK_RAMP_PPM_PER_S"
                                            : "ULLLAS_TEST_RX_CLOCK_RAMP_PPM_PER_S");
    if (!ramp || !*ramp) ramp = getenv("ULLLAS_TEST_CLOCK_RAMP_PPM_PER_S");
    tb->clock_ramp_ppm_per_s = ramp && *ramp ? atof(ramp) : 0.0;

    const char *jit_ms = getenv("ULLLAS_TEST_JITTER_MS");
    const char *jit_pr = getenv("ULLLAS_TEST_JITTER_PROB");
    tb->jitter_ms      = jit_ms && *jit_ms ? atof(jit_ms) : 0.0;
    tb->jitter_prob    = jit_pr && *jit_pr ? atof(jit_pr) : 0.0;
    if (tb->jitter_ms < 0.0) tb->jitter_ms = 0.0;
    if (tb->jitter_prob < 0.0) tb->jitter_prob = 0.0;
    if (tb->jitter_prob > 1.0) tb->jitter_prob = 1.0;

    const char *burst = getenv("ULLLAS_TEST_CALLBACK_BURST");
    tb->burst         = burst && *burst ? atoi(burst) : 1;
    const char *restart = getenv("ULLLAS_TEST_RESTART_AT");
    tb->restart_at      = restart && *restart && !g_restart_done ? atof(restart) : 0.0;

    const char *seed = getenv("ULLLAS_TEST_SEED");
    tb->rng          = seed && *seed ? (unsigned int)strtoul(seed, NULL, 10) : 0x12345678u;

    if (tb->is_sender) {
        const char *wav_in = getenv("ULLLAS_TEST_WAV_IN");
        if (wav_in && *wav_in) {
            if (wav_load(wav_in, num_in_ch, in_channel_map, (int)sample_rate, &tb->wav) != 0) return -1;
            tb->have_wav = 1;
        }
        const char *marker_ms = getenv("ULLLAS_TEST_MARKER_EVERY_MS");
        if (marker_ms && *marker_ms) {
            double ms = atof(marker_ms);
            if (ms > 0.0) {
                tb->marker_interval_frames = (uint64_t)(ms * 0.001 * sample_rate + 0.5);
                if (tb->marker_interval_frames < 1) tb->marker_interval_frames = 1;
                tb->next_marker_frame = tb->marker_interval_frames;
            }
            const char *ev = getenv("ULLLAS_TEST_MARKER_EVENTS");
            if (ev && *ev) tb->marker_events = fopen(ev, "w");
        }
    } else {
        const char *wav_out = getenv("ULLLAS_TEST_WAV_OUT");
        if (wav_out && *wav_out) {
            if (wav_out_open(tb, wav_out) != 0) return -1;
        }
    }

    tb->in_scratch  = (int32_t *)calloc((size_t)(num_in_ch ? num_in_ch : 1) * (size_t)buffer_size, sizeof(int32_t));
    tb->out_scratch = (int32_t *)calloc((size_t)(num_out_ch ? num_out_ch : 1) * (size_t)buffer_size, sizeof(int32_t));
    tb->in_planar   = (int32_t **)calloc((size_t)(num_in_ch ? num_in_ch : 1), sizeof(int32_t *));
    tb->out_planar  = (int32_t **)calloc((size_t)(num_out_ch ? num_out_ch : 1), sizeof(int32_t *));
    int out_scratch_ch = tb->out_wav_channels > 0 ? tb->out_wav_channels : (num_out_ch ? num_out_ch : 1);
    tb->interleaved = (int32_t *)calloc((size_t)out_scratch_ch * (size_t)buffer_size,
                                        sizeof(int32_t));
    if (!tb->in_scratch || !tb->out_scratch || !tb->in_planar || !tb->out_planar || !tb->interleaved) {
        fprintf(stderr, "test backend: allocation failed\n");
        return -1;
    }
    for (int ch = 0; ch < num_in_ch; ch++) {
        tb->in_planar[ch] = tb->in_scratch + (size_t)ch * (size_t)buffer_size;
    }
    for (int ch = 0; ch < num_out_ch; ch++) {
        tb->out_planar[ch] = tb->out_scratch + (size_t)ch * (size_t)buffer_size;
    }

#ifdef _WIN32
    timeBeginPeriod(1);
#endif

    ab->num_input_channels  = num_in_ch;
    ab->num_output_channels = num_out_ch;
    ab->buffer_size         = buffer_size;
    ab->sample_rate         = sample_rate;

    fprintf(stderr,
            "TEST BACKEND: %s, %d ch @ %u Hz, buffer %d, duration %.1fs, clock %.0f ppm%s\n",
            tb->is_sender ? "sender" : "receiver", tb->channels, sample_rate, buffer_size, tb->duration,
            (tb->clock_scale - 1.0) * 1e6,
            tb->is_sender ? (tb->have_wav ? ", WAV input" : ", generated tones")
                          : (tb->out_file ? ", WAV output" : ", no WAV output"));
    return 0;
}

static int test_start(AudioBackend *ab) {
    TestBackend *tb = (TestBackend *)ab;
    if (tb->running) return 0;
    g_test_done   = 0;
    tb->running   = 1;
    tb->finished  = 0;
    tb->callbacks = 0;
    ATOMIC_STORE_INT(&tb->writer_stop, 0);
#ifdef _WIN32
    tb->writer = CreateThread(NULL, 0, writer_thread_entry, tb, 0, NULL);
    tb->writer_valid = tb->writer != NULL;
#else
    tb->writer_valid = pthread_create(&tb->writer, NULL, writer_thread_entry, tb) == 0;
#endif
    if (!tb->writer_valid) {
        tb->running = 0;
        return -1;
    }
#ifdef _WIN32
    tb->thread = CreateThread(NULL, 0, backend_thread_entry, tb, 0, NULL);
    if (!tb->thread) {
        tb->running = 0;
        return -1;
    }
    tb->thread_valid = 1;
    SetThreadPriority(tb->thread, THREAD_PRIORITY_TIME_CRITICAL);
#else
    if (pthread_create(&tb->thread, NULL, backend_thread_entry, tb) != 0) {
        tb->running = 0;
        return -1;
    }
    tb->thread_valid = 1;
#endif
    return 0;
}

static int test_stop(AudioBackend *ab) {
    TestBackend *tb = (TestBackend *)ab;
    tb->running     = 0;
#ifdef _WIN32
    if (tb->thread_valid && tb->thread) {
        WaitForSingleObject(tb->thread, 5000);
        CloseHandle(tb->thread);
        tb->thread       = NULL;
        tb->thread_valid = 0;
    }
#else
    if (tb->thread_valid) {
        pthread_join(tb->thread, NULL);
        tb->thread_valid = 0;
    }
#endif
    if (tb->writer_valid) {
        ATOMIC_STORE_INT(&tb->writer_stop, 1);
#ifdef _WIN32
        WaitForSingleObject(tb->writer, INFINITE);
        CloseHandle(tb->writer);
#else
        pthread_join(tb->writer, NULL);
#endif
        tb->writer_valid = 0;
    }
    return 0;
}

static void test_write_audio_stats(TestBackend *tb) {
    const char *path = getenv("ULLLAS_TEST_AUDIO_STATS");
    if (!path || !*path) return;
    double wall = tb->wall_end > tb->wall_start ? tb->wall_end - tb->wall_start : 0.0;
    double frames = tb->is_sender ? (double)tb->in_pos : (double)tb->out_frames;
    double rate = wall > 1e-9 ? frames / wall : 0.0;
    double busy_avg_ms = tb->callbacks ? tb->busy_total_s / (double)tb->callbacks * 1000.0 : 0.0;
    double late_avg_ms = tb->callbacks ? tb->late_total_s / (double)tb->callbacks * 1000.0 : 0.0;
    FILE *f = fopen(path, "w");
    if (!f) return;
    fprintf(f,
            "{\"role\":\"%s\",\"clock_ppm\":%.6f,\"clock_scale\":%.9f,"
            "\"clock_ramp_ppm_per_s\":%.6f,\"callbacks\":%llu,\"wall_s\":%.6f,"
            "\"frames\":%.0f,\"effective_rate\":%.6f,\"late_callbacks\":%llu,"
            "\"late_avg_ms\":%.4f,\"late_max_ms\":%.4f,"
            "\"callback_busy_avg_ms\":%.4f,\"callback_busy_max_ms\":%.4f,"
            "\"input_underruns\":%llu,\"jitter_events\":%llu}\n",
            tb->is_sender ? "sender" : "receiver", tb->clock_ppm, tb->clock_scale,
            tb->clock_ramp_ppm_per_s, (unsigned long long)tb->callbacks, wall, frames,
            rate, (unsigned long long)tb->late_callbacks,
            late_avg_ms, tb->late_max_s * 1000.0,
            busy_avg_ms, tb->busy_max_s * 1000.0,
            (unsigned long long)tb->input_underruns, (unsigned long long)tb->jitter_events);
    fclose(f);
}

static void test_destroy(AudioBackend *ab) {
    TestBackend *tb = (TestBackend *)ab;
    test_stop(ab);
    test_write_audio_stats(tb);
    if (tb->marker_events) {
        fclose(tb->marker_events);
        tb->marker_events = NULL;
    }
    wav_out_close(tb);
    wav_free(&tb->wav);
    free(tb->in_scratch);
    free(tb->out_scratch);
    free(tb->in_planar);
    free(tb->out_planar);
    free(tb->interleaved);
#ifdef _WIN32
    timeEndPeriod(1);
#endif
    if (getenv("ULLLAS_TEST_VERBOSE")) {
        fprintf(stderr,
                "TEST BACKEND FINISH: callbacks=%llu late=%llu input_underruns=%llu jitter_events=%llu "
                "out_frames=%llu\n",
                (unsigned long long)tb->callbacks, (unsigned long long)tb->late_callbacks,
                (unsigned long long)tb->input_underruns, (unsigned long long)tb->jitter_events,
                (unsigned long long)tb->out_frames);
    }
}

static int test_list_devices(AudioBackend *ab) {
    (void)ab;
    printf("null test backend (headless; WAV input/output via ULLLAS_TEST_WAV_*)\n");
    return 0;
}

static const AudioBackendVtable test_vtable = {
    test_init,
    test_start,
    test_stop,
    test_destroy,
    test_list_devices,
};

AudioBackend *test_backend_create(void) {
    TestBackend *tb = (TestBackend *)calloc(1, sizeof(TestBackend));
    if (!tb) return NULL;
    tb->ab.vtable = &test_vtable;
    return &tb->ab;
}
