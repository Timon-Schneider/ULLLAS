/*
 * Deterministic tests of the complete receive path (and the sender's packets).
 *
 * This includes the real main.c, but time comes from a virtual clock and the
 * packets are handed to rx_handle_packet() directly.  Minutes of streaming
 * with outages, jitter, clock drift and bursty drivers run in milliseconds and
 * give the same result every time, which wall-clock tests cannot.
 *
 * Every sample carries its frame index in the sender's timeline, so the output
 * tells exactly which audio was played when.
 */

static double g_now;
static double test_virtual_seconds(void) {
    return g_now;
}

#define ULLLAS_TEST_VIRTUAL_TIME
#define main ulllas_main
#include "../src/main.c"
#include "udp_chunk.h"
#undef main

static int g_failures = 0;
static int g_checks   = 0;

#define CHECK(cond)                                                                                                    \
    do {                                                                                                               \
        g_checks++;                                                                                                    \
        if (!(cond)) {                                                                                                 \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                            \
            g_failures++;                                                                                              \
        }                                                                                                              \
    } while (0)

#define SR    48000
#define BYTES 6 /* stereo, 24 bit */

/* ---------------------------------------------------------------------- */
/* Simulation                                                             */
/* ---------------------------------------------------------------------- */

typedef struct {
    int    tx_block, rx_block, jitter;
    int    drift_comp;
    int    tx_fec, rx_fec;
    int    drop_parity;               /* the network loses exactly the parity packets */
    int    callback_burst;            /* callbacks run back-to-back */
    double tx_ppm;                    /* sender clock error */
    double net_jitter;                /* mean random delay, s */
    double loss;                      /* packet loss probability */
    double outage_at, outage_len;     /* nothing arrives */
    double stall_at, stall_len;       /* packets queue up, then arrive at once */
    double stall_every;               /* repeat the stall */
    double restart_at, restart_pause; /* sender process restarts */
    double restart_deaf;              /* start of the new stream is not received */
    double stray_at;                  /* one packet from the future ... */
    int    stray_ahead;               /* ... this many packets ahead */
    double rival_from;                /* second sender on the same port */
    double phase;                     /* shifts the callbacks against the packets, s */
    double tx_dropout_at, rx_dropout_at, dropout_len; /* the device stands still for a moment */
    double seconds;
} Sim;

typedef struct {
    ReceiverState st;
    Config        cfg;
    /* Latency in frames: sender position now minus position being played. */
    double latency_mean, latency_max; /* second half of the run */
    double latency_end;               /* last second */
    double silence_max;               /* longest silent gap after the start, s */
    double ratio_max_ppm;             /* second half */
    long   jumps;                     /* discontinuities in the played timeline */
    long   foreign_frames;            /* played frames that are not from the stream */
} Result;

static uint64_t rng;
static double   rnd(void) {
    rng ^= rng << 13;
    rng ^= rng >> 7;
    rng ^= rng << 17;
    return (double)(rng >> 11) * (1.0 / 9007199254740992.0);
}

static void put_samples(uint8_t *p, uint64_t first, int frames, int32_t offset) {
    for (int i = 0; i < frames; i++) {
        uint32_t v = (uint32_t)((first + (uint64_t)i) % 4000000u) + 1u + (uint32_t)offset;
        for (int ch = 0; ch < 2; ch++) {
            *p++ = (uint8_t)v;
            *p++ = (uint8_t)(v >> 8);
            *p++ = (uint8_t)(v >> 16);
        }
    }
}

static void rx_open(Result *r, const Sim *s) {
    ReceiverState *st = &r->st;
    memset(r, 0, sizeof(*r));
    r->cfg.jitter_packets  = (unsigned)s->jitter;
    r->cfg.fec_group_size  = (unsigned)s->rx_fec;
    st->cfg                = &r->cfg;
    st->channels           = 2;
    st->buffer_size        = s->rx_block;
    st->sample_rate        = SR;
    st->bit_depth          = 24;
    st->drift_comp_enabled = s->drift_comp;
    st->fec_enabled        = s->rx_fec > 0;
    st->jitter_target_frames = (int)rx_jitter_packets(&r->cfg) * s->rx_block;
    int max_packet            = udp_compute_max_samples_per_packet(2, 24);
    st->unpack_scratch_frames = (size_t)(max_packet > s->rx_block ? max_packet : s->rx_block);
    st->unpack_scratch        = (int32_t *)calloc(st->unpack_scratch_frames * 2, sizeof(int32_t));
    st->src_buf_frames        = (size_t)s->rx_block * 2 + 128;
    st->src_buf               = (int32_t *)calloc(st->src_buf_frames * 2, sizeof(int32_t));
    st->fade_buf              = (int32_t *)calloc(st->src_buf_frames * 4, sizeof(int32_t));
    CHECK(rb_init(&st->rb, RX_RB_FRAMES, 2) == 0);
    plc_init(&st->plc, 2, SR, 0);
    rate_reset(&st->tx_rate);
    rate_reset(&st->rx_rate);
    tx_clock_publish(st);
    rx_reset_trim(st);
    drift_src_init_capacity(&st->src, 2, st->src_buf_frames + 256);
    st->src_ratio = st->feed_smooth = 1.0;
    if (st->fec_enabled) CHECK(fec_rx_init(&st->fec, s->rx_fec, (size_t)max_packet * BYTES) == 0);
}

static void rx_close(Result *r) {
    rb_destroy(&r->st.rb);
    fec_rx_destroy(&r->st.fec);
    drift_src_destroy(&r->st.src);
    free(r->st.unpack_scratch);
    free(r->st.src_buf);
    free(r->st.fade_buf);
}

static void rx_packet(ReceiverState *st, uint32_t seq, uint64_t ts, int frames, int flags, int fec, const uint8_t *payload,
                      size_t len, double at) {
    /* Exactly sized copy, so that ASAN sees any read past the packet. */
    uint8_t  *copy = (uint8_t *)malloc(len);
    PcmHeader h    = {PCM_PROTO_MAGIC, seq, ts, 24, 2, (uint16_t)frames, SR, (uint8_t)flags, (uint8_t)fec};
    memcpy(copy, payload, len);
    g_now = at;
    rx_handle_packet(st, &h, copy, len, at);
    free(copy);
}

typedef struct {
    double   at;
    uint32_t seq;
    uint64_t ts;
    int      frames, parity, used;
    uint8_t  data[1444];
} Packet;

/* The scripted sender: produces the arriving packets in order. */
typedef struct {
    const Sim *s;
    double     start, last_at;
    long       block;
    int        chunk;
    uint32_t   seq;
    uint64_t   ts;
    int        in_group;
    int        restarted, dropped;
    uint8_t    parity[1444];
    Packet     pending; /* parity following a data packet */
} Tx;

static void tx_next(Tx *t, Packet *p) {
    const Sim *s = t->s;
    for (;;) {
        double when;
        if (t->pending.used) {
            *p              = t->pending;
            t->pending.used = 0;
            when            = p->at;
        } else {
            double rate = SR * (1.0 + s->tx_ppm * 1e-6);
            when        = t->start + (double)(t->block + 1) * s->tx_block / rate;
            if (s->tx_dropout_at > 0 && !t->dropped && t->chunk == 0 && when >= s->tx_dropout_at) {
                t->dropped = 1;
                t->start += s->dropout_len;
                continue;
            }
            if (s->restart_at > 0 && !t->restarted && when >= s->restart_at) {
                t->restarted = 1;
                t->start     = s->restart_at + s->restart_pause;
                t->block     = 0;
                t->chunk     = 0;
                t->seq       = 0;
                t->ts        = 0;
                t->in_group  = 0;
                continue;
            }
            int chunks = udp_chunk_packet_count(s->tx_block, 240);
            int left   = s->tx_block;
            for (int i = 0; i < t->chunk; i++) left -= udp_chunk_size(left, chunks - i, 240);
            p->frames = udp_chunk_size(left, chunks - t->chunk, 240);
            p->seq    = t->seq++;
            p->ts     = t->ts;
            p->parity = 0;
            t->ts += (uint64_t)p->frames;
            put_samples(p->data, p->ts, p->frames, 0);
            when += t->chunk * 10e-6;
            if (++t->chunk == chunks) {
                t->chunk = 0;
                t->block++;
            }
            if (s->tx_fec) {
                if (t->in_group == 0) memset(t->parity, 0, sizeof(t->parity));
                for (int i = 0; i < p->frames * BYTES; i++) t->parity[i] ^= p->data[i];
                if (++t->in_group == s->tx_fec) {
                    t->in_group      = 0;
                    t->pending       = *p;
                    t->pending.seq   = t->seq++;
                    t->pending.parity = 1;
                    t->pending.used  = 1;
                    t->pending.at    = when;
                    memcpy(t->pending.data, t->parity, sizeof(t->parity));
                }
            }
        }
        if (when >= s->outage_at && when < s->outage_at + s->outage_len) continue;
        if (t->restarted && when < t->start + s->restart_deaf) continue;
        if (rnd() < s->loss || (s->drop_parity && p->parity)) continue;
        if (s->net_jitter > 0) when -= s->net_jitter * log(rnd() + 1e-12);
        if (s->stall_len > 0 && when >= s->stall_at) {
            double since = s->stall_every > 0 ? fmod(when - s->stall_at, s->stall_every) : when - s->stall_at;
            if (since < s->stall_len) when += s->stall_len - since;
        }
        p->at      = when > t->last_at ? when : t->last_at + 1e-6;
        t->last_at = p->at;
        return;
    }
}

static void simulate(Result *r, const Sim *s) {
    static Packet next;
    static Tx     tx;
    static int32_t out[2][4096];
    int32_t       *outp[2] = {out[0], out[1]};
    int            burst   = s->callback_burst > 1 ? s->callback_burst : 1;

    rng = 88172645463325252ull;
    memset(&tx, 0, sizeof(tx));
    tx.s = s;
    rx_open(r, s);
    tx_next(&tx, &next);

    double  sum = 0, end_sum = 0, silent_since = -1.0;
    long    n = 0, end_n = 0;
    int64_t prev  = -1;
    int     stray = 0;
    long    rival = 0;
    for (long cb = 0;; cb++) {
        double at = 0.0007 + s->phase + (double)(cb / burst) * burst * s->rx_block / SR + (double)(cb % burst) * 20e-6;
        if (s->rx_dropout_at > 0 && at >= s->rx_dropout_at) at += s->dropout_len;
        if (at >= s->seconds) break;
        while (next.at <= at) {
            rx_packet(&r->st, next.seq, next.ts, next.frames, next.parity, s->tx_fec, next.data,
                      (size_t)next.frames * BYTES, next.at);
            if (s->stray_at > 0 && !stray && next.at >= s->stray_at) {
                stray = 1;
                rx_packet(&r->st, next.seq + (uint32_t)s->stray_ahead, next.ts + (uint64_t)s->stray_ahead * 240u,
                          next.frames, 0, s->tx_fec, next.data, (size_t)next.frames * BYTES, next.at + 1e-6);
            }
            if (s->rival_from > 0 && next.at >= s->rival_from) {
                uint8_t other[240 * BYTES];
                put_samples(other, (uint64_t)rival * 240u, 240, 4100000);
                rx_packet(&r->st, 5000000u + (uint32_t)rival, (uint64_t)rival * 240u, 240, 0, 0, other, sizeof(other),
                          next.at + 2e-6);
                rival++;
            }
            tx_next(&tx, &next);
        }

        g_now = at;
        receiver_callback(NULL, outp, s->rx_block, &r->st);

        double sender_pos = (at - tx.start) * SR * (1.0 + s->tx_ppm * 1e-6);
        for (int i = 0; i < s->rx_block; i++) {
            int32_t v = out[0][i] >> 8;
            if (v == 0) {
                if (silent_since < 0 && prev >= 0) silent_since = at + (double)i / SR;
                continue;
            }
            if (silent_since >= 0) {
                double gap = at + (double)i / SR - silent_since;
                if (gap > r->silence_max) r->silence_max = gap;
                silent_since = -1.0;
            }
            if (v > 4000001) {
                r->foreign_frames++;
                continue;
            }
            int64_t step = (int64_t)v - prev;
            if (prev >= 0 && (step < 0 || step > 2)) r->jumps++;
            prev = v;
        }
        if (at > s->seconds * 0.5 && ATOMIC_LOAD_INT(&r->st.started) && out[0][0] > 0) {
            double pos     = fmod(sender_pos, 4000000.0);
            double latency = pos - (double)(out[0][0] >> 8);
            if (latency > -1000.0) {
                sum += latency;
                n++;
                if (latency > r->latency_max) r->latency_max = latency;
                if (at > s->seconds - 1.0) {
                    end_sum += latency;
                    end_n++;
                }
            }
            double ppm = fabs(r->st.src_ratio - 1.0) * 1e6;
            if (s->drift_comp && ppm > r->ratio_max_ppm) r->ratio_max_ppm = ppm;
        }
    }
    r->latency_mean = n ? sum / (double)n : -1.0;
    r->latency_end  = end_n ? end_sum / (double)end_n : -1.0;
    rx_close(r);
}

static Result g_r;
static Result *run(Sim s) {
    simulate(&g_r, &s);
    return &g_r;
}

/* ---------------------------------------------------------------------- */
/* Receiver tests                                                         */
/* ---------------------------------------------------------------------- */

/* Upper bound of the configured latency: the block being captured, the jitter
 * buffer and the block being played. */
#define NOMINAL(block, jitter) (((jitter) + 2) * (block))

static void test_clean_stream(void) {
    Result *r = run((Sim){.tx_block = 128, .rx_block = 128, .jitter = 2, .seconds = 20});
    CHECK(r->st.underruns == 0 && r->jumps == 0 && r->st.total_packets_lost == 0);
    CHECK(r->latency_max <= NOMINAL(128, 2));
}

/* An outage must not be appended to the latency of everything after it. */
static void test_outage_keeps_latency(void) {
    for (int drift = 0; drift <= 1; drift++) {
        for (int fec = 0; fec <= 4; fec += 4) {
            Result *r = run((Sim){.tx_block = 240, .rx_block = 240, .jitter = 2, .drift_comp = drift, .tx_fec = fec,
                                  .rx_fec = fec, .outage_at = 5, .outage_len = 1.0, .seconds = 30});
            int packets = fec ? fec + 1 : 2;
            CHECK(r->latency_end <= NOMINAL(240, packets));
            CHECK(r->silence_max < 1.1);
            CHECK(r->st.underruns <= 2);
            /* One discontinuity, not a second one when surplus is cut. */
            if (!drift) CHECK(r->jumps == 1);
        }
    }
}

/* Audio queued during a stall (or before the receiver came up) is delivered
 * at once; the surplus is given up again after a while. */
static void test_backlog_is_trimmed(void) {
    for (int drift = 0; drift <= 1; drift++) {
        Result *r = run((Sim){.tx_block = 240, .rx_block = 240, .jitter = 2, .drift_comp = drift, .stall_at = 2,
                              .stall_len = 0.4, .seconds = 30});
        CHECK(r->latency_end <= NOMINAL(240, 2));
        CHECK(r->st.underruns <= 1);
        CHECK(r->ratio_max_ppm < 200.0);
    }
}

/* How much to buffer is decided by --jitter alone: however bad the link is, the
 * receiver must not keep extra latency to avoid the next underrun. */
static void test_bad_link_never_adds_latency(void) {
    for (int drift = 0; drift <= 1; drift++) {
        for (int jitter = 1; jitter <= 3; jitter++) {
            Sim base = {.tx_block = 128, .rx_block = 128, .jitter = jitter, .drift_comp = drift, .tx_ppm = 50,
                        .seconds = 60};

            Sim stalls         = base;
            stalls.stall_at    = 2;
            stalls.stall_len   = 0.040;
            stalls.stall_every = 3;
            Result *r          = run(stalls);
            CHECK(r->st.underruns > 10); /* the stalls do exceed the cushion */
            CHECK(r->latency_mean <= NOMINAL(128, jitter));

            /* Random delays count as network latency (mean 1 ms = 48 frames).
             * Without drift compensation a surplus of less than one block
             * stays, since removing it takes an audible skip. */
            Sim noisy        = base;
            noisy.net_jitter = 1e-3;
            r                = run(noisy);
            CHECK(r->latency_mean <= NOMINAL(128, jitter) + 48 + (drift ? 0 : 128));
        }
    }
}

/* Without drift compensation a fast sender used to add latency without end. */
static void test_uncompensated_drift_is_bounded(void) {
    Result *r = run((Sim){.tx_block = 128, .rx_block = 128, .jitter = 2, .tx_ppm = 200, .seconds = 120});
    CHECK(r->latency_max <= NOMINAL(128, 2) + 128);
    CHECK(r->st.underruns == 0);
}

static void test_stray_packet(void) {
    static const int ahead[] = {60, 200, 2000, 100000, -500};
    for (size_t i = 0; i < sizeof(ahead) / sizeof(ahead[0]); i++) {
        Result *r = run((Sim){.tx_block = 240, .rx_block = 240, .jitter = 2, .stray_at = 5, .stray_ahead = ahead[i],
                              .seconds = 10});
        CHECK(r->st.underruns == 0);
        CHECK(r->jumps == 0);
        CHECK(r->silence_max == 0.0);
    }
}

static void test_second_sender_is_ignored(void) {
    Result *r = run((Sim){.tx_block = 240, .rx_block = 240, .jitter = 2, .rival_from = 3, .seconds = 8});
    CHECK(r->foreign_frames == 0);
    CHECK(r->st.underruns == 0 && r->jumps == 0);
}

/* The new stream must be picked up at once, even if its first packets are
 * missed and its sequence numbers are still behind the old ones. */
static void test_sender_restart(void) {
    for (int fec = 0; fec <= 4; fec += 4) {
        Result *r = run((Sim){.tx_block = 240, .rx_block = 240, .jitter = 2, .tx_fec = fec, .rx_fec = fec,
                              .restart_at = 5, .restart_pause = 0.3, .restart_deaf = 0.5, .seconds = 12});
        CHECK(r->silence_max > 0.7 && r->silence_max < 0.95);
        CHECK(r->latency_end <= NOMINAL(240, fec ? fec + 1 : 2));
    }
}

/* Different buffer sizes and drivers that run callbacks in bursts make the
 * level a sawtooth; drift compensation must not steer it into the ground. */
static void test_block_size_mismatch_and_bursts(void) {
    static const struct {
        int tx, rx, jitter, burst;
    } c[] = {{1024, 256, 1, 1}, {1024, 64, 2, 1}, {512, 128, 2, 1}, {64, 512, 1, 1},
             {256, 256, 1, 2},  {256, 256, 1, 3}, {256, 256, 1, 4}, {240, 240, 2, 4}};
    for (size_t i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
        for (int drift = 0; drift <= 1; drift++) {
            Result *r = run((Sim){.tx_block = c[i].tx, .rx_block = c[i].rx, .jitter = c[i].jitter,
                                  .callback_burst = c[i].burst, .drift_comp = drift, .tx_ppm = drift ? 60 : 0,
                                  .net_jitter = 30e-6, .seconds = 40});
            CHECK(r->st.underruns == 0);
        }
    }
}

/* What does not fit the receiver's block size must not stay in the buffer: up
 * to one (large) block used to be kept as extra latency. */
static void test_unequal_blocks_start_at_target(void) {
    static const struct {
        int tx, rx, jitter;
    } c[] = {{128, 480, 1}, {480, 2048, 3}, {240, 128, 2}, {192, 128, 1}, {512, 256, 2}};
    for (size_t i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
        for (int k = 0; k < 8; k++) {
            Result *r = run((Sim){.tx_block = c[i].tx, .rx_block = c[i].rx, .jitter = c[i].jitter, .drift_comp = k & 1,
                                  .phase = (k / 2) * 0.0009, .seconds = 10});
            CHECK(r->latency_max <= NOMINAL(c[i].rx, c[i].jitter) - c[i].rx + c[i].tx + 8);
            CHECK(r->st.underruns == 0);
        }
    }
}

/* A surplus is only cut while it is there, and never deeper than it is. */
static void test_surplus_trim(void) {
    Sim            s  = {.tx_block = 128, .rx_block = 128, .jitter = 4};
    ReceiverState *st = &g_r.st;
    rx_open(&g_r, &s);
    size_t skip = 0;
    int    n    = 0;
    for (; skip == 0 && n < 1000; n++) skip = rx_surplus_frames(st, 640 + 200, 640, 0, 128, 128);
    CHECK(skip == 200 && n == 375);
    for (skip = 0, n = 0; skip == 0 && n < 1000; n++) skip = rx_surplus_frames(st, 640 + 512, 640, 0, 128, 128);
    CHECK(skip == 512 && n < 300); /* an obvious backlog goes sooner */
    skip = 0;
    for (n = 0; n < 375; n++) skip += rx_surplus_frames(st, n < 370 ? 640 + 200 : 640, 640, 0, 128, 128);
    CHECK(skip == 0);

    /* The cross-fade ends exactly where playback continues, also if the two
     * parts overlap (skip < block); without enough audio nothing is skipped. */
    static int32_t ramp[2 * 1000], out[2 * 100];
    for (int i = 0; i < 2000; i++) ramp[i] = (i / 2) * 1000;
    rb_write_interleaved(&st->rb, ramp, 1000);
    static const struct {
        size_t skip, done;
        int    next;
    } step[] = {{40, 40, 140}, {150, 150, 390}, {0, 0, 490}, {5000, 0, 590}};
    for (size_t i = 0; i < sizeof(step) / sizeof(step[0]); i++) {
        int first = i ? step[i - 1].next : 0;
        skip      = step[i].skip;
        CHECK(rx_read_ring(st, out, 100, &skip) == 100 && skip == step[i].done);
        CHECK(out[0] >= first * 1000 && out[0] <= (first + 2) * 1000);
        CHECK(out[198] <= (step[i].next - 1) * 1000 && out[198] >= (step[i].next - 3) * 1000);
        CHECK(rb_available_read_frames(&st->rb) == (size_t)(1000 - step[i].next));
    }
    rx_close(&g_r);
}

/* The latency must be held, not just the average fill level. */
static void test_drift_compensation(void) {
    static const double ppm[] = {0, 80, -80, 1500, -1500};
    for (size_t i = 0; i < sizeof(ppm) / sizeof(ppm[0]); i++) {
        Result *r = run((Sim){.tx_block = 256, .rx_block = 256, .jitter = 1, .drift_comp = 1, .tx_ppm = ppm[i],
                              .net_jitter = 30e-6, .seconds = 60});
        CHECK(r->st.underruns == 0 && r->st.src_starved == 0);
        CHECK(r->jumps == 0);
        CHECK(r->latency_max - r->latency_mean < 24.0);
        CHECK(fabs(r->ratio_max_ppm - fabs(ppm[i])) < 60.0);
    }
    /* Typical crystals are only some 10 ppm apart.  That must not shift the
     * level: it used to settle a tenth of a block too high. */
    double exact = 0.0;
    for (int ppm = 0; ppm <= 40; ppm += 20) {
        Result *r = run((Sim){.tx_block = 512, .rx_block = 512, .jitter = 1, .drift_comp = 1, .tx_ppm = ppm,
                              .net_jitter = 30e-6, .seconds = 60});
        if (ppm == 0) exact = r->latency_mean;
        CHECK(fabs(r->latency_mean - exact) < 5.0);
    }
    /* Wi-Fi-like jitter: the sender clock must still be measurable. */
    Result *r = run((Sim){.tx_block = 128, .rx_block = 128, .jitter = 4, .drift_comp = 1, .tx_ppm = 300,
                          .net_jitter = 1e-3, .seconds = 60});
    CHECK(fabs(r->ratio_max_ppm - 300.0) < 150.0);
    CHECK(r->st.tx_clock.unc_ppm >= 0.0 && r->st.tx_clock.unc_ppm < DRIFT_FEED_MAX_UNC_PPM);
    CHECK(r->st.underruns <= 1);
}

/* A sound card dropping out for a moment used to bend the pitch by up to 23
 * cents for seconds: its lost frames were mistaken for a slower clock, and the
 * surplus piling up meanwhile was drained without any limit. */
static void test_device_dropout(void) {
    static const int block[] = {128, 256, 512}, ms[] = {1, 5, 20, 60};
    for (size_t i = 0; i < sizeof(block) / sizeof(block[0]); i++) {
        Sim s = {.tx_block = block[i], .rx_block = block[i], .jitter = 2, .drift_comp = 1, .tx_ppm = 40,
                 .net_jitter = 30e-6, .seconds = 20};
        double undisturbed = run(s)->latency_end;
        for (size_t k = 0; k < sizeof(ms) / sizeof(ms[0]); k++) {
            s.dropout_len = ms[k] * 1e-3;
            for (int side = 0; side < 2; side++) {
                s.tx_dropout_at = side ? 15.5 : 0;
                s.rx_dropout_at = side ? 0 : 15.5;
                Result *r = run(s);
                CHECK(r->ratio_max_ppm < 2800.0); /* 5 cents */
                CHECK(r->st.underruns <= 1);
                /* A large surplus is skipped, and that must hit the target; a
                 * small one drains at less than one cent, which takes longer. */
                if (ms[k] == 60 && !side) CHECK(fabs(r->latency_end - undisturbed) < 20.0 + 0.1 * block[i]);
            }
        }
    }
}

static void test_fec(void) {
    /* Recovery works, and costs no more latency than documented. */
    static const int groups[] = {2, 4, 8, 16};
    for (size_t i = 0; i < sizeof(groups) / sizeof(groups[0]); i++) {
        int     n = groups[i];
        Result *r = run((Sim){.tx_block = 128, .rx_block = 128, .jitter = 2, .tx_fec = n, .rx_fec = n, .loss = 0.002,
                              .seconds = 30});
        CHECK(r->st.total_recovered > 10);
        CHECK(r->st.underruns == 0);
        CHECK(r->latency_max <= NOMINAL(128, n + 1));
    }

    /* --jitter 1 stays one packet less than --jitter 2. */
    Result *r1 = run((Sim){.tx_block = 128, .rx_block = 128, .jitter = 1, .tx_fec = 4, .rx_fec = 4, .loss = 0.002,
                           .seconds = 30});
    CHECK(r1->st.total_recovered > 10 && r1->st.underruns == 0);
    CHECK(r1->latency_max <= NOMINAL(128, 4));

    /* Buffer sizes differ: the FEC layout follows the sender's packets. */
    static const int sizes[][2] = {{128, 64}, {128, 192}, {240, 8}, {64, 240}};
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        Result *r = run((Sim){.tx_block = sizes[i][0], .rx_block = sizes[i][1], .jitter = 8, .tx_fec = 4, .rx_fec = 4,
                              .seconds = 5});
        CHECK(r->foreign_frames == 0);
        CHECK(r->st.total_frames_rx > 4 * SR);
        CHECK(r->jumps == 0 || sizes[i][0] > 8 * sizes[i][1]);
    }

    /* Group sizes differ, or only one side uses FEC: play without recovery;
     * parity packets are neither audio nor lost audio. */
    static const int modes[][2] = {{4, 0}, {0, 4}, {9, 4}, {4, 9}};
    for (size_t i = 0; i < 2 * sizeof(modes) / sizeof(modes[0]); i++) {
        const int *mode = modes[i / 2];
        Result    *r    = run((Sim){.tx_block = 128, .rx_block = 128, .jitter = 2, .tx_fec = mode[0], .rx_fec = mode[1],
                                    .drop_parity = i % 2, .seconds = 10});
        CHECK(r->jumps == 0 && r->foreign_frames == 0);
        CHECK(r->st.underruns == 0 && r->st.total_packets_lost == 0);
        CHECK(r->latency_max <= NOMINAL(128, mode[1] ? mode[1] + 1 : 2));
    }
    /* A packet lost right before an unused parity packet has to be concealed
     * like any other, or each one costs a packet of the jitter buffer. */
    double intact = run((Sim){.tx_block = 128, .rx_block = 128, .jitter = 3, .tx_fec = 4, .seconds = 5})->latency_mean;
    Result *r     = run((Sim){.tx_block = 128, .rx_block = 128, .jitter = 3, .tx_fec = 4, .loss = 0.01, .seconds = 60});
    CHECK(r->st.total_packets_lost > 100 && r->st.underruns == 0);
    CHECK(fabs(r->latency_end - intact) < 1.0);
}

/* A device may deliver more frames than one nominal block (CoreAudio). */
static void test_oversized_callback(void) {
    for (int drift = 0; drift <= 1; drift++) {
        Sim            s = {.tx_block = 128, .rx_block = 128, .jitter = 8, .drift_comp = drift};
        static int32_t a[512], b[512];
        int32_t       *outp[2] = {a, b};
        static uint8_t data[128 * BYTES];
        rx_open(&g_r, &s);
        int64_t prev = 0;
        int     bad  = 0;
        for (int k = 0; k < 400; k++) {
            put_samples(data, (uint64_t)k * 128u, 128, 0);
            rx_packet(&g_r.st, (uint32_t)k, (uint64_t)k * 128u, 128, 0, 0, data, sizeof(data), k * 128.0 / SR);
            if (k % 4 != 3) continue;
            receiver_callback(NULL, outp, 512, &g_r.st);
            for (int i = 0; i < 512; i++) {
                int64_t v = a[i] >> 8;
                if (prev > 0 && (v < prev || v > prev + 2)) bad++;
                prev = v;
            }
        }
        CHECK(prev > 0 && bad == 0);
        CHECK(g_r.st.underruns == 0);
        rx_close(&g_r);
    }
}

/* ---------------------------------------------------------------------- */
/* Sender tests (real sockets on loopback)                                */
/* ---------------------------------------------------------------------- */

static void test_sender_packets(void) {
    UdpReceiver rx;
    uint16_t    port = 0;
    for (uint16_t p = 47811; p < 47911 && !port; p++) {
        if (udp_receiver_init(&rx, "127.0.0.1", p, NULL, NULL, false, SR, 2, 24, 240) == 0) port = p;
    }
    CHECK(port != 0);
    if (!port) return;

    static int32_t l[512], r[512];
    for (int i = 0; i < 512; i++) l[i] = r[i] = (i + 1) << 8;
    const int32_t *in[2] = {l, r};
    PcmHeader      h;
    const uint8_t *payload;
    size_t         len;

    /* A packet the network refuses still uses up its sequence number, so the
     * receiver notices the gap instead of losing time unnoticed. */
    UdpSender tx;
    CHECK(udp_sender_init(&tx, "127.0.0.1", port, "0.0.0.0", false, SR, 2, 24, 128, 0) == 0);
    udp_sender_send_planar(&tx, in, 2, 128);
    struct in_addr target = tx.target_addr.sin_addr;
    tx.target_addr.sin_addr.s_addr = htonl(INADDR_BROADCAST); /* not permitted without SO_BROADCAST */
    udp_sender_send_planar(&tx, in, 2, 128);
    tx.target_addr.sin_addr = target;
    udp_sender_send_planar(&tx, in, 2, 128);
    CHECK(tx.total_send_errors == 1 && tx.total_packets_tx == 2);
    CHECK(udp_receiver_recv(&rx, &h, &payload, &len) > 0 && h.seq == 0 && h.timestamp == 0);
    CHECK(udp_receiver_recv(&rx, &h, &payload, &len) > 0 && h.seq == 2 && h.timestamp == 256);
    udp_sender_destroy(&tx);

    /* With FEC, every packet has the payload size of one nominal block, also
     * when the device delivers longer or shorter blocks. */
    static const int blocks[] = {128, 300, 128, 50, 512};
    CHECK(udp_sender_init(&tx, "127.0.0.1", port, "0.0.0.0", false, SR, 2, 24, 128, 2) == 0);
    int total = 0, got = 0;
    for (size_t i = 0; i < sizeof(blocks) / sizeof(blocks[0]); i++) {
        udp_sender_send_planar(&tx, in, 2, blocks[i]);
        total += blocks[i];
    }
    uint8_t acc[128 * BYTES] = {0};
    for (uint32_t k = 0; k < (uint32_t)tx.total_packets_tx; k++) {
        CHECK(udp_receiver_recv(&rx, &h, &payload, &len) > 0);
        CHECK(h.seq == k && len == 128 * BYTES);
        for (size_t i = 0; i < sizeof(acc) && i < len; i++) acc[i] ^= payload[i];
        if (h.flags & PCM_FLAG_PARITY) {
            int nonzero = 0;
            for (size_t i = 0; i < sizeof(acc); i++) nonzero |= acc[i];
            CHECK(nonzero == 0);
        } else {
            CHECK(h.timestamp == (uint64_t)got);
            got += h.num_samples;
        }
    }
    CHECK(got == total);
    udp_sender_destroy(&tx);

    /* A stream in another format is not played, but it is reported. */
    CHECK(rx.foreign_format == 0);
    CHECK(udp_sender_init(&tx, "127.0.0.1", port, "0.0.0.0", false, 44100, 2, 16, 128, 0) == 0);
    udp_sender_send_planar(&tx, in, 2, 128);
    CHECK(udp_receiver_recv(&rx, &h, &payload, &len) == 0);
    CHECK(rx.foreign_format == ((uint64_t)44100 << 16 | 2u << 8 | 16u));
    udp_sender_destroy(&tx);
    udp_receiver_destroy(&rx);
}

static void test_multicast_rejoin(void) {
    UdpReceiver rx;
    uint16_t    port = 0;
    for (uint16_t p = 47911; p < 48011 && !port; p++) {
        if (udp_receiver_init(&rx, "0.0.0.0", p, "239.77.77.78", "127.0.0.1", true, SR, 2, 24, 240) == 0) port = p;
    }
    CHECK(port != 0);
    if (!port) return;
    CHECK(rx.mreq.imr_multiaddr.s_addr != 0);
    /* Lost membership (switch, network came up late): rejoin restores it. */
    setsockopt(rx.sock, IPPROTO_IP, IP_DROP_MEMBERSHIP, (const char *)&rx.mreq, sizeof(rx.mreq));
    udp_receiver_rejoin(&rx);
    udp_receiver_rejoin(&rx); /* repeating it is harmless */
    int dropped = setsockopt(rx.sock, IPPROTO_IP, IP_DROP_MEMBERSHIP, (const char *)&rx.mreq, sizeof(rx.mreq));
    CHECK(dropped == 0); /* it was a member again */
    udp_receiver_destroy(&rx);
}

#ifdef _WIN32
static HWND g_window;
static LRESULT g_answered;
static void broadcast_thread(void *arg) {
    DWORD_PTR result;
    (void)arg;
    g_answered = SendMessageTimeoutA(g_window, WM_NULL, 0, 0, SMTO_NORMAL, 2000, &result);
}

/* The main thread owns the window given to the ASIO driver.  If it does not
 * answer messages, every program broadcasting one hangs. */
static void test_main_thread_answers_messages(void) {
    RtThread t;
    g_window = CreateWindowA("STATIC", "ULLLAS test", WS_POPUP, 0, 0, 0, 0, NULL, NULL, NULL, NULL);
    CHECK(g_window != NULL);
    CHECK(rt_thread_start(&t, broadcast_thread, NULL) == 0);
    DWORD start = GetTickCount();
    main_sleep_ms(300);
    CHECK(GetTickCount() - start >= 250); /* a message must not cut the wait short */
    rt_thread_join(&t);
    CHECK(g_answered != 0);
    DestroyWindow(g_window);
}
#endif

int main(void) {
    test_clean_stream();
    test_outage_keeps_latency();
    test_backlog_is_trimmed();
    test_bad_link_never_adds_latency();
    test_uncompensated_drift_is_bounded();
    test_stray_packet();
    test_second_sender_is_ignored();
    test_sender_restart();
    test_block_size_mismatch_and_bursts();
    test_unequal_blocks_start_at_target();
    test_surplus_trim();
    test_drift_compensation();
    test_device_dropout();
    test_fec();
    test_oversized_callback();
    test_sender_packets();
    test_multicast_rejoin();
#ifdef _WIN32
    test_main_thread_answers_messages();
#endif
    printf("stream tests: %d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
