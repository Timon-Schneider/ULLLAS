/*
 * Deterministic unit tests for the portable parts of ULLLAS:
 * wire format, PCM packing, FEC, PLC, ring buffer and drift SRC.
 *
 * No audio hardware, sockets or OS audio APIs are touched, so this runs on
 * every OS in CI.
 */

#include "config.h"
#include "drift_src.h"
#include "fec.h"
#include "pcm_proto.h"
#include "plc.h"
#include "ringbuffer.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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

static uint32_t rng_state = 0x12345678u;
static uint32_t rnd(void) {
    rng_state = rng_state * 1664525u + 1013904223u;
    return rng_state;
}

/* ---------------------------------------------------------------------- */
/* Wire format                                                            */
/* ---------------------------------------------------------------------- */

static void test_header(void) {
    PcmHeader h;
    memset(&h, 0, sizeof(h));
    h.magic          = PCM_PROTO_MAGIC;
    h.seq            = 0xDEADBEEFu;
    h.timestamp      = 0x0123456789ABCDEFull;
    h.bit_depth      = 24;
    h.channels       = 7;
    h.num_samples    = 321;
    h.sample_rate    = 96000;
    h.flags          = PCM_FLAG_PARITY;
    h.fec_group_size = 5;

    uint8_t buf[PCM_HEADER_SIZE];
    pcm_header_write(buf, &h);
    CHECK(buf[0] == 'U' && buf[1] == 'L' && buf[2] == 'L' && buf[3] == 'B');

    PcmHeader r;
    memset(&r, 0, sizeof(r));
    CHECK(pcm_header_read(buf, &r) == 1);
    CHECK(r.seq == h.seq);
    CHECK(r.timestamp == h.timestamp);
    CHECK(r.bit_depth == h.bit_depth);
    CHECK(r.channels == h.channels);
    CHECK(r.num_samples == h.num_samples);
    CHECK(r.sample_rate == h.sample_rate);
    CHECK(r.flags == h.flags);
    CHECK(r.fec_group_size == h.fec_group_size);

    buf[0] ^= 1;
    CHECK(pcm_header_read(buf, &r) == 0);
}

/* ---------------------------------------------------------------------- */
/* PCM pack/unpack                                                        */
/* ---------------------------------------------------------------------- */

static uint32_t sample_mask(int bits) {
    if (bits == 16) return 0xFFFF0000u;
    if (bits == 24) return 0xFFFFFF00u;
    return 0xFFFFFFFFu;
}

static void test_pcm_roundtrip(void) {
    static const int depths[]   = {16, 24, 32};
    static const int chans[]    = {1, 2, 3, 16};
    static const int framess[]  = {1, 7, 128, 1000};

    for (size_t di = 0; di < sizeof(depths) / sizeof(depths[0]); di++) {
        int bits = depths[di];
        for (size_t ci = 0; ci < sizeof(chans) / sizeof(chans[0]); ci++) {
            int ch = chans[ci];
            for (size_t fi = 0; fi < sizeof(framess) / sizeof(framess[0]); fi++) {
                int      frames = framess[fi];
                size_t   n      = (size_t)ch * (size_t)frames;
                int32_t *inter  = (int32_t *)malloc(n * sizeof(int32_t));
                int32_t *out    = (int32_t *)malloc(n * sizeof(int32_t));
                size_t   bps    = (size_t)pcm_bytes_per_sample(bits);
                uint8_t *packed = (uint8_t *)malloc(n * bps);
                CHECK(inter && out && packed);
                if (!inter || !out || !packed) {
                    free(inter);
                    free(out);
                    free(packed);
                    continue;
                }

                uint32_t mask = sample_mask(bits);
                for (size_t i = 0; i < n; i++) {
                    uint32_t u = rnd();
                    memcpy(&inter[i], &u, sizeof(u));
                    inter[i] = (int32_t)((uint32_t)inter[i] & mask);
                }

                size_t got = pcm_pack_interleaved(inter, ch, frames, bits, packed, n * bps);
                CHECK(got == n * bps);
                got = pcm_unpack_interleaved(packed, got, ch, bits, out, frames);
                CHECK(got == (size_t)frames);
                for (size_t i = 0; i < n; i++) {
                    CHECK((uint32_t)out[i] == ((uint32_t)inter[i] & mask));
                }

                /* Capacity failure must be reported, not overrun. */
                if (n * bps > 0) {
                    CHECK(pcm_pack_interleaved(inter, ch, frames, bits, packed, n * bps - 1) == 0);
                }
                /* max_samples clamps. */
                if (frames > 1) {
                    got = pcm_unpack_interleaved(packed, n * bps, ch, bits, out, 1);
                    CHECK(got == 1);
                }

                /* Planar packing must match interleaved output. */
                int32_t **planar = (int32_t **)calloc((size_t)ch, sizeof(int32_t *));
                CHECK(planar != NULL);
                if (planar) {
                    for (int c = 0; c < ch; c++) planar[c] = (int32_t *)malloc((size_t)frames * sizeof(int32_t));
                    for (int c = 0; c < ch; c++) {
                        for (int f = 0; f < frames; f++) planar[c][f] = inter[(size_t)f * (size_t)ch + (size_t)c];
                    }
                    uint8_t *packed2 = (uint8_t *)malloc(n * bps);
                    CHECK(packed2 != NULL);
                    if (packed2) {
                        CHECK(pcm_pack((const int32_t *const *)planar, ch, frames, bits, packed2, n * bps) == n * bps);
                        CHECK(memcmp(packed, packed2, n * bps) == 0);
                        free(packed2);
                    }
                    for (int c = 0; c < ch; c++) free(planar[c]);
                    free(planar);
                }

                /* Short input is rejected; exactly one frame is accepted. */
                size_t frame_size = bps * (size_t)ch;
                CHECK(pcm_unpack_interleaved(packed, frame_size - 1, ch, bits, out, frames) == 0);
                CHECK(pcm_unpack_interleaved(packed, frame_size, ch, bits, out, frames) == 1);

                free(inter);
                free(out);
                free(packed);
            }
        }
    }
}

/* ---------------------------------------------------------------------- */
/* FEC                                                                    */
/* ---------------------------------------------------------------------- */

typedef struct {
    int      calls;
    int      nulls;
    int      recovered;
    uint32_t seq[64];
    int      rec[64];
    uint8_t  payload[64][32];
} FecCapture;

static void fec_capture_cb(uint32_t seq, uint16_t num_samples, const uint8_t *payload, int recovered, void *ud) {
    (void)num_samples;
    FecCapture *c = (FecCapture *)ud;
    if (c->calls >= 64) return;
    c->seq[c->calls] = seq;
    c->rec[c->calls] = recovered;
    if (payload) {
        memcpy(c->payload[c->calls], payload, 32);
        if (recovered) c->recovered++;
    } else {
        c->nulls++;
    }
    c->calls++;
}

static void test_fec(void) {
    const int group = 4;
    const int psize = 16;
    uint8_t   data[4][16];
    uint8_t   parity[16];

    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 16; j++) data[i][j] = (uint8_t)(i * 31 + j * 7 + 1);
    }

    FecTxState tx;
    CHECK(fec_tx_init(&tx, group, psize) == 0);
    int emitted = 0;
    for (int i = 0; i < group; i++) {
        int r = fec_tx_on_data(&tx, data[i], psize);
        if (i == group - 1) {
            CHECK(r == 1);
            memcpy(parity, fec_tx_parity_buf(&tx), psize);
            fec_tx_clear_after_emit(&tx);
            emitted = 1;
        } else {
            CHECK(r == 0);
        }
    }
    CHECK(emitted == 1);
    CHECK(fec_tx_init(&tx, 1, psize) != 0);
    fec_tx_destroy(&tx);

    /* Drop data packet 2; parity seq 4 should recover it. */
    {
        FecRxState rx;
        CHECK(fec_rx_init(&rx, group, psize) == 0);
        FecCapture cap;
        memset(&cap, 0, sizeof(cap));

        for (int i = 0; i < 4; i++) {
            if (i == 2) continue;
            fec_rx_process(&rx, (uint32_t)i, 0, 128, data[i], psize, fec_capture_cb, &cap);
        }
        fec_rx_process(&rx, 4, 1, 128, parity, psize, fec_capture_cb, &cap);
        CHECK(cap.calls == 4);
        CHECK(cap.nulls == 0);
        CHECK(cap.recovered == 1);
        CHECK(cap.seq[0] == 0 && cap.seq[1] == 1 && cap.seq[2] == 2 && cap.seq[3] == 3);
        CHECK(cap.rec[2] == 1);
        CHECK(memcmp(cap.payload[2], data[2], psize) == 0);
        fec_rx_destroy(&rx);
    }

    /* Two losses in one group are unrecoverable and must be signaled as NULL. */
    {
        FecRxState rx;
        CHECK(fec_rx_init(&rx, group, psize) == 0);
        FecCapture cap;
        memset(&cap, 0, sizeof(cap));
        fec_rx_process(&rx, 0, 0, 128, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 3, 0, 128, data[3], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 4, 1, 128, parity, psize, fec_capture_cb, &cap);
        /* Recovery is ambiguous until the window advances; the next group's
         * first packet flushes the incomplete group as two NULL slots. */
        fec_rx_process(&rx, 5, 0, 128, data[0], psize, fec_capture_cb, &cap);
        CHECK(cap.nulls == 2);
        CHECK(cap.recovered == 0);
        fec_rx_destroy(&rx);
    }

    /* Duplicates and a short payload must not crash or corrupt state. */
    {
        FecRxState rx;
        CHECK(fec_rx_init(&rx, group, psize) == 0);
        FecCapture cap;
        memset(&cap, 0, sizeof(cap));
        fec_rx_process(&rx, 0, 0, 128, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 0, 0, 128, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 1, 0, 128, data[1], 4, fec_capture_cb, &cap); /* truncated */
        fec_rx_process(&rx, 2, 0, 128, data[2], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 3, 0, 128, data[3], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 4, 1, 128, parity, psize, fec_capture_cb, &cap);
        CHECK(cap.calls == 4);
        CHECK(cap.recovered == 1); /* packet 1 is recoverable despite truncation */
        fec_rx_destroy(&rx);
    }

    /* A huge forward seq jump must terminate quickly and re-arm. */
    {
        FecRxState rx;
        CHECK(fec_rx_init(&rx, group, psize) == 0);
        FecCapture cap;
        memset(&cap, 0, sizeof(cap));
        fec_rx_process(&rx, 0, 0, 128, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 0x10000000u, 0, 128, data[1], psize, fec_capture_cb, &cap);
        CHECK(cap.calls < 64);
        fec_rx_destroy(&rx);
    }

    /* Sequence-space wrap near UINT32_MAX must not make the window-advance
     * loop run forever after `head + window` wraps. */
    {
        FecRxState rx;
        CHECK(fec_rx_init(&rx, 2, 1) == 0);
        FecCapture cap;
        memset(&cap, 0, sizeof(cap));
        uint8_t one = 0x55;
        fec_rx_process(&rx, 0xFFFFFFFFu, 0, 128, &one, 1, fec_capture_cb, &cap);
        fec_rx_process(&rx, 0u, 0, 128, &one, 1, fec_capture_cb, &cap);
        fec_rx_flush(&rx, fec_capture_cb, &cap);
        CHECK(cap.calls < 64);
        fec_rx_destroy(&rx);
    }
}

/* ---------------------------------------------------------------------- */
/* PLC                                                                    */
/* ---------------------------------------------------------------------- */

static void test_plc(void) {
    PlcState p;
    int32_t  pkt[2] = {1000000, -2000000};
    int32_t  out[300 * 2];

    plc_init(&p, 2, 48000, 0);
    memset(out, 0x5A, sizeof(out));
    plc_conceal(&p, 300, out);
    for (int i = 0; i < 600; i++) CHECK(out[i] == 0);

    plc_init(&p, 2, 48000, 1);
    plc_observe_packet(&p, pkt, 1);
    memset(out, 0, sizeof(out));
    plc_conceal(&p, 300, out);
    CHECK(out[0] == pkt[0]);
    CHECK(out[1] == pkt[1]);
    CHECK(llabs((long long)out[239 * 2 + 0]) <= llabs((long long)pkt[0]));
    CHECK(out[240 * 2 + 0] == 0);
    CHECK(out[299 * 2 + 1] == 0);

    /* Monotonic fade toward zero in absolute value. */
    int64_t prev = llabs((long long)out[0]);
    for (int i = 1; i < 240; i++) {
        int64_t cur = llabs((long long)out[i * 2]);
        CHECK(cur <= prev);
        prev = cur;
    }
}

/* ---------------------------------------------------------------------- */
/* Ring buffer                                                            */
/* ---------------------------------------------------------------------- */

static void test_ringbuffer(void) {
    RingBuffer rb;
    CHECK(rb_init(&rb, 8, 3) == 0);
    CHECK(rb.frame_count == 8);

    int32_t *a = (int32_t *)malloc(8 * 3 * sizeof(int32_t));
    int32_t *b = (int32_t *)malloc(8 * 3 * sizeof(int32_t));
    int32_t *frame = (int32_t *)malloc(8 * 3 * sizeof(int32_t));
    CHECK(a && b && frame);
    if (!a || !b || !frame) return;

    for (int i = 0; i < 8; i++) {
        for (int c = 0; c < 3; c++) a[i * 3 + c] = i * 10 + c;
    }

    CHECK(rb_write_interleaved(&rb, a, 6) == 6);
    CHECK(rb_available_read_frames(&rb) == 6);
    CHECK(rb_read_interleaved(&rb, b, 4) == 4);
    for (int i = 0; i < 4; i++) {
        for (int c = 0; c < 3; c++) CHECK(b[i * 3 + c] == a[i * 3 + c]);
    }
    CHECK(rb_available_read_frames(&rb) == 2);

    /* Write 4 more frames: wraps around the end of the ring. */
    for (int i = 0; i < 4; i++) {
        for (int c = 0; c < 3; c++) frame[i * 3 + c] = 100 + i * 10 + c;
    }
    CHECK(rb_write_interleaved(&rb, frame, 4) == 4);
    CHECK(rb_read_interleaved(&rb, b, 6) == 6);
    for (int i = 0; i < 2; i++) {
        for (int c = 0; c < 3; c++) CHECK(b[i * 3 + c] == a[(i + 4) * 3 + c]);
    }
    for (int i = 0; i < 4; i++) {
        for (int c = 0; c < 3; c++) CHECK(b[(i + 2) * 3 + c] == frame[i * 3 + c]);
    }

    /* Planar write/read equivalence. */
    int32_t *p0 = frame + 0;
    int32_t *p1 = frame + 8;
    int32_t *p2 = frame + 16;
    for (int i = 0; i < 8; i++) {
        p0[i] = i;
        p1[i] = 100 + i;
        p2[i] = 200 + i;
    }
    const int32_t *w[3] = {p0, p1, p2};
    int32_t       *r0   = a;
    int32_t       *r1   = a + 8;
    int32_t       *r2   = a + 16;
    int32_t       *r[3] = {r0, r1, r2};
    CHECK(rb_write(&rb, w, 8) == 8);
    CHECK(rb_read(&rb, r, 8) == 8);
    for (int i = 0; i < 8; i++) {
        CHECK(r0[i] == p0[i]);
        CHECK(r1[i] == p1[i]);
        CHECK(r2[i] == p2[i]);
    }

    CHECK(rb_write_interleaved(&rb, a, 3) == 3);
    rb_reset(&rb);
    CHECK(rb_available_read_frames(&rb) == 0);

    rb_destroy(&rb);
    free(a);
    free(b);
    free(frame);
}

/* ---------------------------------------------------------------------- */
/* Drift SRC                                                              */
/* ---------------------------------------------------------------------- */

static void test_drift_src(void) {
    DriftSrc s;
    drift_src_init(&s, 1);
    CHECK(s.buf != NULL);

    int32_t in[4096];
    for (int i = 0; i < 4096; i++) {
        in[i] = (int32_t)(sin(2.0 * 3.141592653589793 * 1000.0 * i / 48000.0) * 1000000000.0);
    }

    /* Starvation: no input must produce silence, not stale data. */
    int32_t outbuf[256];
    int32_t *outp[1] = {outbuf};
    size_t   produced = 999;
    CHECK(drift_src_process(&s, outp, 128, &produced) == 0);
    CHECK(produced == 0);
    for (int i = 0; i < 128; i++) CHECK(outbuf[i] == 0);

    /* Prime and process at unity ratio. */
    drift_src_push(&s, in, 2048);
    CHECK(drift_src_avail(&s) == 2048);
    memset(outbuf, 0, sizeof(outbuf));
    size_t consumed = drift_src_process(&s, outp, 256, &produced);
    CHECK(consumed > 0);
    CHECK(produced == 256);
    int64_t energy = 0;
    for (int i = 0; i < 256; i++) energy += llabs((long long)outbuf[i]);
    CHECK(energy > 0);
    CHECK(drift_src_avail(&s) == 2048 - consumed);

    /* Non-unity ratios steer the FIFO without underflow/crash. */
    drift_src_set_ratio(&s, 1.002);
    for (int k = 0; k < 8; k++) {
        if (drift_src_avail(&s) < 512) drift_src_push(&s, in, 256);
        consumed = drift_src_process(&s, outp, 128, &produced);
        CHECK(consumed <= drift_src_avail(&s) + consumed);
        CHECK(produced <= 128);
    }
    drift_src_set_ratio(&s, 0.998);
    for (int k = 0; k < 8; k++) {
        if (drift_src_avail(&s) < 512) drift_src_push(&s, in, 256);
        consumed = drift_src_process(&s, outp, 128, &produced);
        CHECK(produced <= 128);
    }

    drift_src_destroy(&s);
}

static void test_config_client_name(void) {
    {
        char *argv[] = {"ulllas", "send", "--jack-name", "ulllas-tx1", NULL};
        Config cfg;
        CHECK(config_parse(&cfg, 4, argv) == 0);
        CHECK(strcmp(cfg.client_name, "ulllas-tx1") == 0);
    }
    {
        char *argv[] = {"ulllas", "recv", "--client-name", "ulllas-rx2", NULL};
        Config cfg;
        CHECK(config_parse(&cfg, 4, argv) == 0);
        CHECK(strcmp(cfg.client_name, "ulllas-rx2") == 0);
    }
    {
        char *argv[] = {"ulllas", "recv", "--name", "rx3", NULL};
        Config cfg;
        CHECK(config_parse(&cfg, 4, argv) == 0);
        CHECK(strcmp(cfg.client_name, "rx3") == 0);
    }
    {
        char *argv[] = {"ulllas", "recv", "--jack-name", "bad:name", NULL};
        Config cfg;
        CHECK(config_parse(&cfg, 4, argv) != 0);
    }
}

int main(void) {
    test_config_client_name();
    test_header();
    test_pcm_roundtrip();
    test_fec();
    test_plc();
    test_ringbuffer();
    test_drift_src();

    printf("unit tests: %d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
