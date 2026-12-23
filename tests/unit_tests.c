/*
 * Deterministic unit tests for the portable parts of ULLLAS:
 * wire format, PCM packing, FEC, PLC, ring buffer, drift SRC and drift control.
 *
 * No audio hardware, sockets or OS audio APIs are touched, so this runs on
 * every OS in CI.
 */

#include "config.h"
#include "drift_ctl.h"
#include "drift_src.h"
#include "fec.h"
#include "pcm_proto.h"
#include "plc.h"
#include "ringbuffer.h"
#include "udp_chunk.h"
#include "burst_est.h"
#include "rate_est.h"
#include "rx_seq.h"
#include "sample_conv.h"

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

/* A documented product defect is still a test failure.  The local findings
 * ledger explains the issue; the assertion must not be skipped or downgraded. */
#define CHECK_DOCUMENTED(cond, issue)                                                                                  \
    do {                                                                                                               \
        g_checks++;                                                                                                    \
        if (!(cond)) {                                                                                                 \
            fprintf(stderr, "FAIL %s:%d: %s [%s]\n", __FILE__, __LINE__, #cond, issue);                               \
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
    size_t   copy_len; /* payload_size of the test currently running */
    uint32_t seq[64];
    uint16_t ns[64];
    int      rec[64];
    uint8_t  payload[64][32];
} FecCapture;

static void fec_capture_cb(uint32_t seq, uint16_t num_samples, const uint8_t *payload, int recovered, void *ud) {
    FecCapture *c = (FecCapture *)ud;
    if (c->calls >= 64) return;
    if (c->copy_len > sizeof(c->payload[0])) c->copy_len = sizeof(c->payload[0]);
    c->seq[c->calls] = seq;
    c->ns[c->calls] = num_samples;
    c->rec[c->calls] = recovered;
    if (payload) {
        memcpy(c->payload[c->calls], payload, c->copy_len);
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
    fec_tx_destroy(&tx);
    CHECK(fec_tx_init(&tx, 1, psize) != 0);
    fec_tx_destroy(&tx);

    /* Drop data packet 2; parity seq 4 should recover it. */
    {
        FecRxState rx;
        CHECK(fec_rx_init(&rx, group, psize) == 0);
        FecCapture cap;
        memset(&cap, 0, sizeof(cap));
        cap.copy_len = (size_t)psize;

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
        cap.copy_len = (size_t)psize;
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
        cap.copy_len = (size_t)psize;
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
        cap.copy_len = (size_t)psize;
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
        cap.copy_len = 1; /* this block uses a one-byte payload */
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

static void test_fec_reorder_and_flush(void) {
    const int group = 4;
    const int psize = 16;
    uint8_t data[4][16];
    uint8_t parity[16];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 16; j++) data[i][j] = (uint8_t)(i * 31 + j * 7 + 1);

    FecTxState tx;
    CHECK(fec_tx_init(&tx, group, psize) == 0);
    for (int i = 0; i < group; i++) {
        int r = fec_tx_on_data(&tx, data[i], psize);
        if (i == group - 1) {
            CHECK(r == 1);
            memcpy(parity, fec_tx_parity_buf(&tx), psize);
            fec_tx_clear_after_emit(&tx);
        }
    }
    fec_tx_destroy(&tx);

    /* Parity arrives before the last data packet: the group must be
     * recovered and emitted, and the late original must be dropped. */
    {
        FecRxState rx;
        FecCapture cap;
        CHECK(fec_rx_init(&rx, group, psize) == 0);
        memset(&cap, 0, sizeof(cap));
        cap.copy_len = (size_t)psize;
        fec_rx_process(&rx, 0, 0, 128, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 1, 0, 128, data[1], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 3, 0, 128, data[3], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 4, 1, 128, parity, psize, fec_capture_cb, &cap);
        CHECK(cap.calls == 4);
        CHECK(cap.recovered == 1);
        CHECK(cap.seq[2] == 2);
        CHECK(cap.rec[2] == 1);
        CHECK(memcmp(cap.payload[2], data[2], psize) == 0);
        fec_rx_process(&rx, 2, 0, 128, data[2], psize, fec_capture_cb, &cap);
        CHECK(cap.calls == 4); /* late original ignored */
        fec_rx_destroy(&rx);
    }

    /* A sender that stops mid-group must not emit NULLs for packets that
     * were never sent. */
    {
        FecRxState rx;
        FecCapture cap;
        CHECK(fec_rx_init(&rx, group, psize) == 0);
        memset(&cap, 0, sizeof(cap));
        cap.copy_len = (size_t)psize;
        fec_rx_process(&rx, 0, 0, 128, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 1, 0, 128, data[1], psize, fec_capture_cb, &cap);
        fec_rx_flush(&rx, fec_capture_cb, &cap);
        CHECK(cap.calls == 2);
        CHECK(cap.nulls == 0);
        fec_rx_destroy(&rx);
    }

    /* A huge forward jump must re-arm; a following group must still be
     * emitted instead of leaving the receiver permanently confused. */
    {
        FecRxState rx;
        FecCapture cap;
        CHECK(fec_rx_init(&rx, group, psize) == 0);
        memset(&cap, 0, sizeof(cap));
        cap.copy_len = (size_t)psize;
        fec_rx_process(&rx, 0, 0, 128, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 0x10000000u, 0, 128, data[1], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 0x10000001u, 0, 128, data[2], psize, fec_capture_cb, &cap);
        CHECK(cap.calls < 64);
        fec_rx_destroy(&rx);
    }
}

static void test_fec_sequence_wrap(void) {
    const int psize = 4;
    uint8_t a[4] = {1, 2, 3, 4};
    uint8_t b[4] = {5, 6, 7, 8};
    uint8_t parity[4];
    for (int i = 0; i < psize; i++) parity[i] = (uint8_t)(a[i] ^ b[i]);

    FecRxState rx;
    FecCapture cap;
    CHECK(fec_rx_init(&rx, 2, psize) == 0);
    memset(&cap, 0, sizeof(cap));
    cap.copy_len = (size_t)psize;
    fec_rx_process(&rx, 0xFFFFFFFFu, 0, 128, a, psize, fec_capture_cb, &cap);
    fec_rx_process(&rx, 0u, 0, 128, b, psize, fec_capture_cb, &cap);
    fec_rx_process(&rx, 1u, 1, 128, parity, psize, fec_capture_cb, &cap);
    fec_rx_flush(&rx, fec_capture_cb, &cap);
    CHECK_DOCUMENTED(cap.calls == 2 && cap.nulls == 0
                    && cap.seq[0] == 0xFFFFFFFFu && cap.seq[1] == 0u,
                "FEC parity-slot detection breaks when the group wraps UINT32_MAX");
    fec_rx_destroy(&rx);
}


static void test_fec_short_oversized(void) {
    const int psize = 8;
    uint8_t data[4][8];
    uint8_t payload32[32];
    uint8_t parity[8];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 8; j++) data[i][j] = (uint8_t)(i * 17 + j + 1);
    for (int i = 0; i < 32; i++) payload32[i] = (uint8_t)(i * 3 + 1);

    FecTxState tx;
    CHECK(fec_tx_init(&tx, 4, psize) == 0);
    for (int i = 0; i < 4; i++) {
        int r = fec_tx_on_data(&tx, data[i], psize);
        if (i == 3) {
            CHECK(r == 1);
            memcpy(parity, fec_tx_parity_buf(&tx), psize);
            fec_tx_clear_after_emit(&tx);
        }
    }
    fec_tx_destroy(&tx);

    FecRxState rx;
    FecCapture cap;
    CHECK(fec_rx_init(&rx, 4, psize) == 0);
    memset(&cap, 0, sizeof(cap));
    cap.copy_len = (size_t)psize;
    fec_rx_process(&rx, 0, 0, 128, data[0], psize, fec_capture_cb, &cap);
    fec_rx_process(&rx, 1, 0, 128, data[1], psize, fec_capture_cb, &cap);
    fec_rx_process(&rx, 2, 0, 128, data[2], 3, fec_capture_cb, &cap); /* short */
    fec_rx_process(&rx, 3, 0, 128, payload32, sizeof(payload32), fec_capture_cb, &cap); /* oversized */
    fec_rx_process(&rx, 4, 1, 128, parity, psize, fec_capture_cb, &cap);
    CHECK(cap.calls == 4);
    CHECK(cap.nulls == 0);
    CHECK(cap.recovered == 1); /* short packet 2 recovered */
    fec_rx_destroy(&rx);

    /* Mismatched sample counts must not crash or corrupt the group. */
    FecRxState rx2;
    FecCapture cap2;
    CHECK(fec_rx_init(&rx2, 4, psize) == 0);
    memset(&cap2, 0, sizeof(cap2));
    cap2.copy_len = (size_t)psize;
    fec_rx_process(&rx2, 0, 0, 128, data[0], psize, fec_capture_cb, &cap2);
    fec_rx_process(&rx2, 1, 0, 64, data[1], psize, fec_capture_cb, &cap2);
    fec_rx_process(&rx2, 2, 0, 96, data[2], psize, fec_capture_cb, &cap2);
    fec_rx_process(&rx2, 3, 0, 64, data[3], psize, fec_capture_cb, &cap2);
    fec_rx_process(&rx2, 4, 1, 64, parity, psize, fec_capture_cb, &cap2);
    CHECK(cap2.calls == 4);
    CHECK(cap2.nulls == 0);
    fec_rx_destroy(&rx2);
}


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

    /* Consecutive 128-frame losses (the real packet size) must continue the
     * fade from where the previous concealment ended, not restart at full
     * amplitude.  A restart produces a sawtooth every packet. */
    plc_init(&p, 2, 48000, 1);
    plc_observe_packet(&p, pkt, 1);
    int32_t first[128 * 2], second[128 * 2];
    plc_conceal(&p, 128, first);
    plc_conceal(&p, 128, second);
    int64_t end_first = llabs((long long)first[127 * 2]);
    int64_t start_second = llabs((long long)second[0]);
    CHECK_DOCUMENTED(start_second <= end_first,
                "PLC concealment restarts a full-amplitude fade on consecutive packets");
    CHECK(llabs((long long)second[127 * 2]) <= start_second);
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

    /* A reset requested by the producer takes effect when the consumer
     * applies it, drops exactly what was written before the request, and is
     * reported even if there was nothing left to drop. */
    CHECK(rb_apply_reset(&rb) == 0);
    CHECK(rb_write_interleaved(&rb, a, 3) == 3);
    rb_request_reset(&rb);
    CHECK(rb_available_read_frames(&rb) == 3);
    CHECK(rb_write_interleaved(&rb, frame, 2) == 2);
    CHECK(rb_apply_reset(&rb) == 1);
    CHECK(rb_apply_reset(&rb) == 0);
    CHECK(rb_available_read_frames(&rb) == 2);
    CHECK(rb_read_interleaved(&rb, b, 1) == 1 && b[0] == frame[0]);
    CHECK(rb_skip(&rb, 5) == 1 && rb_available_read_frames(&rb) == 0);
    rb_request_reset(&rb);
    CHECK(rb_apply_reset(&rb) == 1);

    /* Full-buffer clamping and partial reads. */
    CHECK(rb_write_interleaved(&rb, a, 8) == 8);
    CHECK(rb_write_interleaved(&rb, a, 1) == 0);
    CHECK(rb_available_write_frames(&rb) == 0);
    CHECK(rb_read_interleaved(&rb, b, 5) == 5);
    CHECK(rb_available_read_frames(&rb) == 3);
    CHECK(rb_read_interleaved(&rb, b, 20) == 3);
    CHECK(rb_available_read_frames(&rb) == 0);
    CHECK(rb_available_write_frames(&rb) == 8);

    /* Non-power-of-two capacities round up; empty reads are no-ops. */
    RingBuffer rb2;
    CHECK(rb_init(&rb2, 10, 1) == 0);
    CHECK(rb2.frame_count == 16);
    CHECK(rb_read_interleaved(&rb2, a, 4) == 0);
    CHECK(rb_read(&rb2, (int32_t *const *)&a, 0) == 0);
    rb_destroy(&rb2);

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
    size_t available_before = 0;
    for (int k = 0; k < 8; k++) {
        if (drift_src_avail(&s) < 512) drift_src_push(&s, in, 256);
        available_before = drift_src_avail(&s);
        consumed = drift_src_process(&s, outp, 128, &produced);
        CHECK(consumed <= available_before);
        CHECK(drift_src_avail(&s) == available_before - consumed);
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

static void test_drift_src_fidelity(void) {
    DriftSrc s;
    drift_src_init(&s, 1);
    CHECK(s.buf != NULL);

    int32_t in[4096];
    int32_t outbuf[512];
    int32_t *outp[1] = {outbuf};
    for (int i = 0; i < 4096; i++)
        in[i] = (int32_t)(sin(2.0 * 3.141592653589793 * 1000.0 * i / 48000.0) * 1000000000.0);

    /* At unity ratio the resampler is a pure integer delay. */
    drift_src_set_ratio(&s, 1.0);
    drift_src_push(&s, in, 2048);
    size_t produced = 0;
    size_t available_before = drift_src_avail(&s);
    size_t consumed = drift_src_process(&s, outp, 512, &produced);
    CHECK(produced == 512);
    CHECK(consumed <= available_before);
    CHECK(drift_src_avail(&s) == available_before - consumed);
    int64_t err = 0;
    for (int i = 10; i < 200; i++) {
        int64_t d = (int64_t)outbuf[i] - (int64_t)in[i];
        if (d < 0) d = -d;
        if (d > err) err = d;
    }
    CHECK(err < 1000000); /* < 0.1 % of the 1e9 sine amplitude */
    int64_t energy = 0;
    for (int i = 0; i < 512; i++) energy += llabs((long long)outbuf[i]);
    CHECK(energy > 0);

    /* Non-unity ratios must keep producing bounded, non-silent audio. */
    for (double ratio = 0.998; ratio <= 1.0021; ratio += 0.002) {
        drift_src_set_ratio(&s, ratio);
        if (drift_src_avail(&s) < 1024) drift_src_push(&s, in, 512);
        produced = 0;
        consumed = drift_src_process(&s, outp, 256, &produced);
        CHECK(produced <= 256);
        CHECK(consumed <= drift_src_avail(&s) + consumed);
        energy = 0;
        for (int i = 0; i < (int)produced; i++) energy += llabs((long long)outbuf[i]);
        CHECK(produced == 0 || energy > 0);
    }

    /* Starvation must zero-fill, not replay stale samples, and reset. */
    DriftSrc starved;
    drift_src_init(&starved, 1);
    memset(outbuf, 0x5A, sizeof(outbuf));
    produced = 999;
    CHECK(drift_src_process(&starved, outp, 128, &produced) == 0);
    CHECK(produced == 0);
    for (int i = 0; i < 128; i++) CHECK(outbuf[i] == 0);
    drift_src_push(&starved, in, 512);
    produced = 0;
    CHECK(drift_src_process(&starved, outp, 128, &produced) == 128);
    drift_src_reset(&starved);
    CHECK(drift_src_avail(&starved) == 0);
    drift_src_destroy(&starved);

    /* Multi-channel SRC keeps both channels alive. */
    DriftSrc multi;
    drift_src_init(&multi, 2);
    int32_t inter[2048];
    for (int i = 0; i < 1024; i++) {
        inter[2 * i]     = (int32_t)(sin(2.0 * 3.141592653589793 * 500.0 * i / 48000.0) * 1e8);
        inter[2 * i + 1] = (int32_t)(sin(2.0 * 3.141592653589793 * 1500.0 * i / 48000.0) * 1e8);
    }
    int32_t multi_out_a[256], multi_out_b[256];
    int32_t *multi_outp[2] = {multi_out_a, multi_out_b};
    drift_src_push(&multi, inter, 1024);
    produced = 0;
    CHECK(drift_src_process(&multi, multi_outp, 128, &produced) == 128);
    int64_t ea = 0, eb = 0;
    for (int i = 0; i < 128; i++) {
        ea += llabs((long long)multi_out_a[i]);
        eb += llabs((long long)multi_out_b[i]);
    }
    CHECK(ea > 0 && eb > 0);
    drift_src_destroy(&multi);

    /* Non-unity ratios must remain waveform-correlated, not just non-silent. */
    static const double ratios[] = {1.0002, 0.9998};
    for (size_t ri = 0; ri < sizeof(ratios) / sizeof(ratios[0]); ri++) {
        DriftSrc rs;
        drift_src_init(&rs, 1);
        drift_src_set_ratio(&rs, ratios[ri]);
        drift_src_push(&rs, in, 4096);
        produced = 0;
        consumed = drift_src_process(&rs, outp, 512, &produced);
        CHECK(produced == 512);
        CHECK(consumed > 0);
        double best = -1.0;
        for (int lag = 0; lag <= 4; lag++) {
            double dot = 0.0, na = 0.0, nb = 0.0;
            for (int i = 100; i < 400; i++) {
                double a = (double)in[i + lag];
                double b = (double)outbuf[i];
                dot += a * b;
                na += a * a;
                nb += b * b;
            }
            double c = dot / (sqrt(na * nb) + 1e-18);
            if (c > best) best = c;
        }
        CHECK(best > 0.98);
        drift_src_destroy(&rs);
    }

    /* A full 256-frame output block at a legal clock ratio must only reserve
     * the actual TAPS/2 interpolation lookahead (not all 16 taps) so a
     * one-packet jitter cushion is not starved at packet-arrival boundaries. */
    static const double tight_ratios[] = {1.0015, 0.9985, 1.0020, 0.9980};
    for (size_t ri = 0; ri < sizeof(tight_ratios) / sizeof(tight_ratios[0]); ri++) {
        DriftSrc ts;
        drift_src_init(&ts, 1);
        drift_src_set_ratio(&ts, tight_ratios[ri]);
        CHECK(drift_src_input_needed(&ts, 256) <= 264);
        drift_src_push(&ts, in, 264);
        produced = 0;
        consumed = drift_src_process(&ts, outp, 256, &produced);
        CHECK(produced == 256);
        CHECK(consumed > 0 && consumed <= 264);
        int64_t energy_ts = 0;
        for (int i = 0; i < 256; i++) energy_ts += llabs((long long)outbuf[i]);
        CHECK(energy_ts > 0);
        drift_src_destroy(&ts);

        /* A one-packet retained cushion can be a couple of frames short of
         * the full kernel's right half at a late packet boundary.  The
         * final outputs must still be produced without dropping the block or
         * letting the missing-tap extrapolation blow up. */
        drift_src_init(&ts, 1);
        drift_src_set_ratio(&ts, tight_ratios[ri]);
        drift_src_push(&ts, in, 257);
        produced = 0;
        consumed = drift_src_process(&ts, outp, 256, &produced);
        CHECK(produced == 256);
        CHECK(consumed > 0 && consumed <= 257);
        energy_ts = 0;
        int32_t peak_ts = 0;
        for (int i = 0; i < 256; i++) {
            energy_ts += llabs((long long)outbuf[i]);
            int32_t a = outbuf[i] >= 0 ? outbuf[i] : -outbuf[i];
            if (a > peak_ts) peak_ts = a;
        }
        CHECK(energy_ts > 0);
        CHECK(peak_ts < 1500000000);
        drift_src_destroy(&ts);

        /* With a full block retained and a non-integer read phase, ratio < 1
         * can put the final output position just past the end of the retained
         * block.  That is still a full block from an intact one-packet
         * cushion, not starvation: extrapolate the final virtual frame. */
        drift_src_init(&ts, 1);
        drift_src_set_ratio(&ts, tight_ratios[ri]);
        ts.read_frac = 0.9;
        drift_src_push(&ts, in, 256);
        produced = 0;
        consumed = drift_src_process(&ts, outp, 256, &produced);
        CHECK(produced == 256);
        CHECK(consumed > 0 && consumed <= 256);
        energy_ts = 0;
        peak_ts = 0;
        for (int i = 0; i < 256; i++) {
            energy_ts += llabs((long long)outbuf[i]);
            int32_t a = outbuf[i] >= 0 ? outbuf[i] : -outbuf[i];
            if (a > peak_ts) peak_ts = a;
        }
        CHECK(energy_ts > 0);
        CHECK(peak_ts < 1500000000);
        drift_src_destroy(&ts);
    }

    /* Large receiver blocks (e.g. 2048 frames) need an explicitly sized
     * staging FIFO and must produce a full block without starvation. */
    {
        DriftSrc big;
        drift_src_init_capacity(&big, 2, 8192);
        CHECK(big.buf != NULL);
        drift_src_set_ratio(&big, 1.0015);
        int32_t *big_in = (int32_t *)calloc(4096u * 2u, sizeof(int32_t));
        int32_t *big_l  = (int32_t *)calloc(2048u, sizeof(int32_t));
        int32_t *big_r  = (int32_t *)calloc(2048u, sizeof(int32_t));
        CHECK(big_in && big_l && big_r);
        for (int i = 0; i < 4096; i++) {
            big_in[2 * i]     = (int32_t)(sin(2.0 * 3.141592653589793 * 440.0 * i / 48000.0) * 5e8);
            big_in[2 * i + 1] = (int32_t)(sin(2.0 * 3.141592653589793 * 880.0 * i / 48000.0) * 5e8);
        }
        drift_src_push(&big, big_in, 4096);
        int32_t *big_outp[2] = {big_l, big_r};
        produced = 0;
        consumed = drift_src_process(&big, big_outp, 2048, &produced);
        CHECK(produced == 2048);
        CHECK(consumed > 0 && consumed <= 4096);
        int64_t el = 0, er = 0;
        for (int i = 0; i < 2048; i++) {
            el += llabs((long long)big_l[i]);
            er += llabs((long long)big_r[i]);
        }
        CHECK(el > 0 && er > 0);
        free(big_in);
        free(big_l);
        free(big_r);
        drift_src_destroy(&big);
    }

    drift_src_destroy(&s);
}


static void test_pcm_invalid(void) {
    int32_t in[4] = {1, 2, 3, 4};
    int32_t out[4] = {0};
    uint8_t buf[16];
    CHECK(pcm_pack_interleaved(in, 0, 1, 16, buf, sizeof(buf)) == 0);
    CHECK(pcm_pack_interleaved(in, 256, 1, 16, buf, sizeof(buf)) == 0);
    CHECK(pcm_pack_interleaved(in, 2, 0, 16, buf, sizeof(buf)) == 0);
    CHECK(pcm_pack_interleaved(in, 2, 1, 16, buf, 3) == 0);
    CHECK(pcm_unpack_interleaved(buf, 1, 2, 16, out, 4) == 0);
    CHECK(pcm_unpack_interleaved(buf, 4, 0, 16, out, 4) == 0);
    CHECK(pcm_unpack_interleaved(buf, 4, 2, 16, out, 0) == 0);
    CHECK_DOCUMENTED(pcm_pack_interleaved(in, 2, 1, 0, buf, sizeof(buf)) == 0,
                "invalid PCM bit depth 0 is silently treated as 32-bit");
}

static void test_udp_chunk_plan(void) {
    static const int limits[] = {1, 2, 7, 16, 64, 120, 128, 160, 180, 240,
                                 241, 480, 512, 4096};
    for (size_t li = 0; li < sizeof(limits) / sizeof(limits[0]); li++) {
        int max_per_pkt = limits[li];
        int failures    = 0;
        for (int samples = 1; samples <= 1024; samples++) {
            int packets = udp_chunk_packet_count(samples, max_per_pkt);
            int ok = packets >= 1 &&
                     packets == (samples + max_per_pkt - 1) / max_per_pkt &&
                     (packets - 1) * max_per_pkt < samples;
            int offset    = 0;
            int min_chunk = samples + 1;
            int max_chunk = 0;
            for (int i = 0; ok && i < packets; i++) {
                int remaining = samples - offset;
                int left      = packets - i;
                int chunk     = udp_chunk_size(remaining, left, max_per_pkt);
                if (chunk < 1 || chunk > max_per_pkt || chunk > remaining) {
                    ok = 0;
                    break;
                }
                if (chunk < min_chunk) min_chunk = chunk;
                if (chunk > max_chunk) max_chunk = chunk;
                offset += chunk;
            }
            if (!ok || offset != samples || max_chunk - min_chunk > 1) {
                if (failures < 3) {
                    fprintf(stderr, "FAIL chunk plan samples=%d max=%d offset=%d\n",
                            samples, max_per_pkt, offset);
                }
                failures++;
            }
        }
        CHECK(failures == 0);
    }
    /* Specific regression: 256 frames of 2ch/24-bit data with a 240-frame
     * MTU limit must split 128+128, not 240+16. */
    CHECK(udp_chunk_packet_count(256, 240) == 2);
    CHECK(udp_chunk_size(256, 2, 240) == 128);
    CHECK(udp_chunk_size(128, 1, 240) == 128);
    /* 241 and 481 used to become 240+1 and 240+240+1. */
    CHECK(udp_chunk_packet_count(241, 240) == 2);
    CHECK(udp_chunk_size(241, 2, 240) == 121);
    CHECK(udp_chunk_size(120, 1, 240) == 120);
    CHECK(udp_chunk_packet_count(481, 240) == 3);
    CHECK(udp_chunk_size(481, 3, 240) == 161);
    CHECK(udp_chunk_size(320, 2, 240) == 160);
    CHECK(udp_chunk_size(160, 1, 240) == 160);

    CHECK(udp_chunk_packet_count(0, 240) == 0);
    CHECK(udp_chunk_packet_count(256, 0) == 0);
    CHECK(udp_chunk_size(0, 2, 240) == 0);
    CHECK(udp_chunk_size(256, 0, 240) == 0);
    CHECK(udp_chunk_size(256, 2, 0) == 0);
}

static void test_plc_history(void) {
    PlcState p;
    int32_t out[64];
    plc_init(&p, 2, 48000, 1);
    memset(out, 0x7F, sizeof(out));
    plc_conceal(&p, 32, out);
    for (int i = 0; i < 64; i++) CHECK(out[i] == 0);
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

static int parse_config(char **argv, int argc) {
    Config cfg;
    return config_parse(&cfg, argc, argv);
}

static void test_config_validation(void) {
    {
        char *argv[] = {"ulllas", "send", NULL};
        Config cfg;
        CHECK(config_parse(&cfg, 2, argv) == 0);
        CHECK(cfg.is_sender);
        CHECK(cfg.in_channel_count == 2);
        CHECK(cfg.sample_rate == 48000);
        CHECK(cfg.bit_depth == 24);
        CHECK(cfg.buffer_size == 128);
        CHECK(cfg.jitter_packets == 2);
    }
    {
        char *argv[] = {"ulllas", "recv", "--out-channels", "1,0", "--sample-rate", "44100",
                        "--bit-depth", "16", "--buffer", "64", "--jitter", "8", "--fec", "16",
                        "--plc", "--drift-comp", NULL};
        Config cfg;
        CHECK(config_parse(&cfg, 16, argv) == 0);
        CHECK(!cfg.is_sender);
        CHECK(cfg.out_channel_count == 2);
        CHECK(cfg.out_channel_map[0] == 1 && cfg.out_channel_map[1] == 0);
        CHECK(cfg.sample_rate == 44100);
        CHECK(cfg.bit_depth == 16);
        CHECK(cfg.buffer_size == 64);
        CHECK(cfg.jitter_packets == 8);
        CHECK(cfg.fec_group_size == 16);
        CHECK(cfg.plc && cfg.drift_comp);
    }
    {
        char *bad_bit[] = {"ulllas", "recv", "--bit-depth", "8", NULL};
        char *bad_rate1[] = {"ulllas", "recv", "--sample-rate", "7999", NULL};
        char *bad_rate2[] = {"ulllas", "recv", "--sample-rate", "384001", NULL};
        char *bad_buf1[] = {"ulllas", "recv", "--buffer", "7", NULL};
        char *bad_buf2[] = {"ulllas", "recv", "--buffer", "4097", NULL};
        char *bad_jit1[] = {"ulllas", "recv", "--jitter", "0", NULL};
        char *bad_jit2[] = {"ulllas", "recv", "--jitter", "9", NULL};
        char *bad_fec1[] = {"ulllas", "recv", "--fec", "1", NULL};
        char *bad_fec2[] = {"ulllas", "recv", "--fec", "17", NULL};
        char *bad_opt[] = {"ulllas", "recv", "--no-such-option", NULL};
        char *missing[] = {"ulllas", "recv", "--port", NULL};
        CHECK(parse_config(bad_bit, 4) != 0);
        CHECK(parse_config(bad_rate1, 4) != 0);
        CHECK(parse_config(bad_rate2, 4) != 0);
        CHECK(parse_config(bad_buf1, 4) != 0);
        CHECK(parse_config(bad_buf2, 4) != 0);
        CHECK(parse_config(bad_jit1, 4) != 0);
        CHECK(parse_config(bad_jit2, 4) != 0);
        CHECK(parse_config(bad_fec1, 4) != 0);
        CHECK(parse_config(bad_fec2, 4) != 0);
        CHECK(parse_config(bad_opt, 3) != 0);
        CHECK(parse_config(missing, 3) != 0);
    }
    {
        char *argv[] = {"ulllas", "send", "--target", "192.168.1.5:9000", NULL};
        Config cfg;
        CHECK(config_parse(&cfg, 4, argv) == 0);
        CHECK(strcmp(cfg.target_addr, "192.168.1.5") == 0);
    }
    {
        char *empty[] = {"ulllas", "recv", "--out-channels", "", NULL};
        char *bad[] = {"ulllas", "recv", "--out-channels", "left,right", NULL};
        Config cfg;
        CHECK_DOCUMENTED(config_parse(&cfg, 4, empty) != 0,
                    "empty channel list is silently replaced with defaults");
        CHECK_DOCUMENTED(config_parse(&cfg, 4, bad) != 0,
                    "non-numeric channel list is accepted as channel 0");
    }
    {
        char *argv[] = {"ulllas", "recv", "--port", "70000", NULL};
        Config cfg;
        CHECK_DOCUMENTED(config_parse(&cfg, 4, argv) != 0,
                    "--port above 65535 silently wraps to uint16_t");
    }
}

/* Data must not wait for the end of its group, only for a missing packet. */
static void test_fec_emits_in_order_immediately(void) {
    enum { N = 4, P = 8 };
    uint8_t data[N][P], parity[P] = {0};
    for (int i = 0; i < N; i++)
        for (int j = 0; j < P; j++) parity[j] ^= data[i][j] = (uint8_t)(i * 29 + j * 5 + 3);

    FecRxState rx;
    FecCapture cap;
    CHECK(fec_rx_init(&rx, N, P) == 0);
    memset(&cap, 0, sizeof(cap));
    cap.copy_len = P;
    fec_rx_process(&rx, 0, 0, 128, data[0], P, fec_capture_cb, &cap);
    CHECK(cap.calls == 1);
    fec_rx_process(&rx, 2, 0, 128, data[2], P, fec_capture_cb, &cap);
    fec_rx_process(&rx, 3, 0, 128, data[3], P, fec_capture_cb, &cap);
    CHECK(cap.calls == 1); /* 1 is missing: hold 2 and 3 */
    fec_rx_process(&rx, 4, 1, 128, parity, P, fec_capture_cb, &cap);
    CHECK(cap.calls == 4 && cap.recovered == 1 && cap.nulls == 0);
    CHECK(memcmp(cap.payload[1], data[1], P) == 0);

    /* Joining in the middle of a group: nothing before was ever expected. */
    fec_rx_reset(&rx);
    memset(&cap, 0, sizeof(cap));
    cap.copy_len = P;
    fec_rx_process(&rx, 102, 0, 128, data[2], P, fec_capture_cb, &cap);
    CHECK(cap.calls == 1 && cap.seq[0] == 102 && cap.nulls == 0);

    /* Payload size follows the stream within the allocated capacity. */
    CHECK(fec_rx_set_payload_size(&rx, 4) == 0 && rx.payload_size == 4);
    CHECK(fec_rx_set_payload_size(&rx, P + 1) != 0 && fec_rx_set_payload_size(&rx, 0) != 0);
    fec_rx_destroy(&rx);
}

static void test_rx_seq(void) {
    const double p = 128.0 / 48000.0;
    RxSeq        s;
    uint32_t     missing;
    memset(&s, 0, sizeof(s));
    CHECK(rx_seq_check(&s, 0xFFFFFFFEu, p, 0.000, &missing) == RX_SEQ_OK && missing == 0);
    CHECK(rx_seq_check(&s, 0xFFFFFFFFu, p, 0.003, &missing) == RX_SEQ_OK && missing == 0);
    CHECK(rx_seq_check(&s, 1u, p, 0.009, &missing) == RX_SEQ_OK && missing == 1); /* wraps */
    CHECK(rx_seq_check(&s, 1u, p, 0.009, &missing) == RX_SEQ_DUP);
    CHECK(rx_seq_check(&s, 0u, p, 0.010, &missing) == RX_SEQ_LATE);
    CHECK(rx_seq_check(&s, 5000u, p, 0.011, &missing) == RX_SEQ_FOREIGN);
    CHECK(rx_seq_check(&s, 5001u, p, 0.012, &missing) == RX_SEQ_FOREIGN); /* stream still alive */
    CHECK(rx_seq_check(&s, 2u, p, 0.013, &missing) == RX_SEQ_OK && missing == 0);
    /* A gap that matches the elapsed time is an outage, not another stream. */
    CHECK(rx_seq_check(&s, 2u + 3750u, p, 10.013, &missing) == RX_SEQ_OK && missing == 3749);
    /* A restart needs two consecutive packets after a pause. */
    CHECK(rx_seq_check(&s, 70u, p, 10.2, &missing) == RX_SEQ_LATE);
    CHECK(rx_seq_check(&s, 90u, p, 10.21, &missing) == RX_SEQ_LATE);
    CHECK(rx_seq_check(&s, 91u, p, 10.22, &missing) == RX_SEQ_RESTART);
    CHECK(rx_seq_check(&s, 92u, p, 10.23, &missing) == RX_SEQ_OK && missing == 0);
}

static void test_burst_est(void) {
    BurstEst b;
    memset(&b, 0, sizeof(b));
    uint32_t e = 0;
    /* 1024-frame blocks in five packets. */
    for (int k = 0; k < 20; k++)
        for (int i = 0; i < 5; i++) e = burst_add(&b, i < 4 ? 205 : 204, k * 1024.0 / 48000 + i * 2e-5, 48000);
    CHECK(e == 1024);
    /* Now and then the network merges two blocks: not structural. */
    memset(&b, 0, sizeof(b));
    for (int k = 0; k < 40; k++) {
        double at = (k % 4 == 0 ? k + 1 : k) * 128.0 / 48000;
        e         = burst_add(&b, 128, at + k * 1e-9, 48000);
    }
    CHECK(e == 128);
}

static void test_rate_estimator(void) {
    RateEstimator e;
    rate_reset(&e);
    CHECK(!e.valid && e.rate == 1.0);

    /* Late-only delays, as from Wi-Fi or a busy scheduler. */
    const double true_rate = 1.0 + 250e-6;
    double       t = 100.0;
    uint64_t     f = 0;
    for (int k = 0; k < 4000; k++) {
        double delay = 1.5e-3 * -log((double)(rnd() >> 8) / 16777216.0 + 1e-9);
        rate_add(&e, f, t + delay, 48000.0);
        f += 128;
        t = 100.0 + (double)f / (48000.0 * true_rate);
    }
    CHECK(e.valid);
    CHECK(fabs(e.rate - true_rate) < 60e-6);
    CHECK(e.slope_unc_ppm < 60.0);
    CHECK(fabs(rate_position(&e, t, 48000.0) - (double)f) < 48.0);

    /* A reordered packet is ignored, one absurd counter value (stray packet)
     * must not poison or freeze the estimate. */
    rate_add(&e, f - 1000, t, 48000.0);
    CHECK(e.valid);
    rate_add(&e, (uint64_t)1 << 60, t, 48000.0);
    for (int k = 0; k < 1000; k++) {
        rate_add(&e, f, t, 48000.0);
        f += 128;
        t += 128.0 / (48000.0 * true_rate);
    }
    CHECK(e.valid && fabs(e.rate - true_rate) < 20e-6);
}

/* Feeds 128-frame blocks for `seconds` at `ppm`; returns the largest error of an
 * estimate that claims to be good. */
static double rate_feed(RateEstimator *e, double *t, uint64_t *f, double seconds, double ppm) {
    double worst = 0.0;
    for (int k = 0; k < (int)(seconds * 375.0); k++) {
        *t += 128.0 / (48000.0 * (1.0 + ppm * 1e-6));
        *f += 128;
        rate_add(e, *f, *t + 100e-6 * -log((double)(rnd() >> 8) / 16777216.0 + 1e-9), 48000.0);
        if (e->valid && e->slope_unc_ppm < 60.0) worst = fmax(worst, fabs((e->rate - 1.0) * 1e6 - ppm));
    }
    return worst;
}

static void test_rate_estimator_dropouts(void) {
    /* A device that drops out for a moment loses frames for good.  That is a
     * step, not a clock running hundreds of ppm slow for the next seconds. */
    static const double dropout_ms[] = {0.5, 1, 2, 5, 20, 100};
    for (size_t i = 0; i < sizeof(dropout_ms) / sizeof(dropout_ms[0]); i++) {
        RateEstimator e;
        double        t = 0.0;
        uint64_t      f = 0;
        rate_reset(&e);
        rate_feed(&e, &t, &f, 6.0, 40.0);
        t += dropout_ms[i] * 1e-3;
        CHECK(rate_feed(&e, &t, &f, 1.5, 40.0) < 60.0);
        t += dropout_ms[i] * 1e-3;
        CHECK(rate_feed(&e, &t, &f, 6.0, 40.0) < 60.0);
        CHECK(e.valid && fabs(rate_position(&e, t, 48000.0) - (double)f) < 12.0);
    }
    /* A clock that really changes its speed still has to be followed. */
    RateEstimator e;
    double        t = 0.0;
    uint64_t      f = 0;
    rate_reset(&e);
    rate_feed(&e, &t, &f, 6.0, 0.0);
    rate_feed(&e, &t, &f, 5.0, 400.0);
    CHECK(e.valid && fabs(e.rate - 1.0004) < 20e-6);
}

/* ---------------------------------------------------------------------- */
/* Drift control                                                          */
/* ---------------------------------------------------------------------- */

/* A buffer for the controller to work on: a sender `ppm` too fast writes one
 * block at a time, playback takes frames / ratio per block. */
typedef struct {
    DriftCtl c;
    double   ppm;
    int      block;
    double   unc;             /* of both clock estimates; negative: none yet */
    double   t, write, read;  /* s, frames */
    uint64_t played;
    double   want;
    double   level;           /* true average before the block is taken */
    double   level_min, level_max, dev_max; /* since plant_run() began; dev: |ratio - 1| */
} Plant;

static void plant_init(Plant *p, int sample_rate, int block, double ppm, double unc, double offset) {
    memset(p, 0, sizeof(*p));
    drift_ctl_init(&p->c, sample_rate, block);
    p->block = block;
    p->ppm   = ppm;
    p->unc   = unc;
    p->want  = 3.0 * block;
    p->write = 1e6 + p->want + offset - block; /* plant_step() adds a block first */
    p->read  = 1e6;
}

static double plant_step(Plant *p) {
    double rate = p->c.sample_rate;
    p->t += p->block / rate;
    p->write += p->block * (1.0 + p->ppm * 1e-6);
    p->played += (uint64_t)p->block;
    p->level = p->write - p->read;

    /* What is really there moves by one block around the average. */
    double     there = (floor(p->write / p->block) + 0.5) * p->block - floor(p->read);
    DriftInput in    = {.block  = {.now        = p->t,
                                   .frames     = (size_t)p->block,
                                   .level      = there > 0.0 ? (size_t)there : 0,
                                   .want       = (size_t)p->want,
                                   .tx_burst   = (size_t)p->block,
                                   .rx_burst   = (size_t)p->block,
                                   .skip_limit = (size_t)p->block * 2},
                        .read   = (uint64_t)p->read,
                        .tx     = {1.0 + p->ppm * 1e-6, p->unc, p->t, p->write},
                        .rx     = {1.0, p->unc, p->t, (double)p->played},
                        .played = p->played};
    double     ratio = drift_ctl_step(&p->c, &in);
    p->read += p->block / ratio;
    return ratio;
}

static void plant_run(Plant *p, double seconds) {
    p->level_min = 1e300;
    p->level_max = -1e300;
    p->dev_max   = 0.0;
    for (double end = p->t + seconds; p->t < end;) {
        double ratio = plant_step(p);
        p->level_min = fmin(p->level_min, p->level);
        p->level_max = fmax(p->level_max, p->level);
        p->dev_max   = fmax(p->dev_max, fabs(ratio - 1.0));
    }
}

#define ONE_CENT 0.000578

/* Whatever the format, playback follows the sender's clock and holds the level. */
static void test_drift_ctl_follows_clock(void) {
    static const int    rates[]  = {8000, 44100, 48000, 192000};
    static const int    blocks[] = {32, 128, 512, 4096};
    static const double ppm[]    = {0, 20, -20, 300, -1500, 3000};
    for (size_t r = 0; r < 4; r++) {
        for (size_t b = 0; b < 4; b++) {
            for (size_t k = 0; k < 6; k++) {
                Plant p;
                plant_init(&p, rates[r], blocks[b], ppm[k], 1.0, 0.0);
                plant_run(&p, 60.0);
                plant_run(&p, 10.0);
                CHECK(fabs(p.c.ratio * (1.0 + ppm[k] * 1e-6) - 1.0) < 5e-6);
                CHECK(fabs(p.level - p.want) < 2.0 + 0.05 * blocks[b]);
                /* Identical clocks: bit-exact passthrough, not just close to it. */
                if (ppm[k] == 0) CHECK(p.dev_max == 0.0);
            }
        }
    }
}

/* A wrong level is corrected inaudibly (less than one cent) and without
 * overshooting, which would cost cushion or add latency. */
static void test_drift_ctl_corrects_level(void) {
    static const int blocks[] = {64, 256, 1024};
    for (size_t b = 0; b < 3; b++) {
        double block = blocks[b];
        for (int side = -1; side <= 1; side += 2) {
            Plant p;
            plant_init(&p, 48000, blocks[b], 0.0, 1.0, side * 0.5 * block);
            plant_run(&p, 90.0);
            CHECK(p.dev_max < ONE_CENT);
            CHECK(fabs(p.level - p.want) < 0.12 * block);
            if (side < 0) CHECK(p.level_max < p.want + 0.1 * block);
            else CHECK(p.level_min > p.want - 0.1 * block);
        }
    }
}

/* Constant level: the correction as a function of the offset. */
static double drift_ctl_response(double offset, double skip_limit) {
    DriftCtl   c;
    DriftInput in = {.block = {.frames = 480, .want = 2000, .level = (size_t)(2000.0 + offset),
                               .skip_limit = (size_t)skip_limit},
                     .tx = {.unc_ppm = -1.0}, .rx = {.unc_ppm = -1.0}};
    drift_ctl_init(&c, 48000, 480);
    for (int i = 0; i < 6000; i++) drift_ctl_step(&c, &in);
    return (c.ratio - 1.0 - c.centre) * 48000.0; /* frames per second */
}

static void test_drift_ctl_trim_curve(void) {
    CHECK(fabs(drift_ctl_response(0, 960)) < 1e-6);
    /* A deficit counts from the first frame on, up to the pitch limit. */
    CHECK(fabs(drift_ctl_response(-30, 960) - 10.0) < 0.01);
    CHECK(fabs(drift_ctl_response(-480, 960) - 24.0) < 0.01);
    /* A tenth of a block too much is ignored, then the same applies ... */
    CHECK(fabs(drift_ctl_response(48, 960)) < 1e-6);
    CHECK(fabs(drift_ctl_response(48 + 30, 960) + 10.0) < 0.01);
    CHECK(fabs(drift_ctl_response(384, 960) + 24.0) < 0.01);
    /* ... until it is more than packets and blocks can explain ... */
    CHECK(fabs(drift_ctl_response(384 + 300, 960) + 100.0) < 0.01);
    /* ... but no further than to the point where it is skipped anyway. */
    CHECK(fabs(drift_ctl_response(960, 960) + 192.0) < 0.01);
    CHECK(fabs(drift_ctl_response(5000, 960) + 192.0) < 0.01);
}

/* Clock estimates that cannot be trusted must not reach the pitch. */
static void test_drift_ctl_ignores_bad_clocks(void) {
    static const double unc[] = {-1.0, 60.0, 5000.0};
    for (size_t i = 0; i < 3; i++) {
        Plant p;
        plant_init(&p, 48000, 128, 0.0, unc[i], 0.0);
        for (int k = 0; k < 4000; k++) {
            p.ppm = k % 2 ? 9000.0 : -9000.0; /* the estimates are nonsense, the average is right */
            plant_step(&p);
        }
        CHECK(p.c.feed == 1.0);
        CHECK(fabs(p.c.ratio - 1.0) < ONE_CENT);
    }
    /* Good ones are averaged over a quarter of a second, except for the first. */
    Plant p;
    plant_init(&p, 48000, 48, 100.0, 1.0, 0.0);
    plant_step(&p);
    CHECK(fabs((p.c.feed - 1.0) * 1e6 + 100.0) < 0.1);
    p.ppm = 200.0;
    plant_run(&p, 0.25);
    CHECK(fabs((p.c.feed - 1.0) * 1e6 + 163.2) < 1.0);

    /* The last good estimate stays in use while there is none. */
    plant_init(&p, 48000, 128, 500.0, 1.0, 0.0);
    plant_run(&p, 20.0);
    p.unc = -1.0;
    plant_run(&p, 20.0);
    CHECK(fabs(p.c.feed * (1.0 + 500e-6) - 1.0) < 1e-6);
    CHECK(fabs(p.level - p.want) < 64.0);

    /* One that is impossible is not a clock difference either. */
    plant_init(&p, 48000, 128, 50000.0, 1.0, 0.0);
    plant_step(&p);
    CHECK(p.c.feed == 1.0 && !p.c.feed_known);
}

/* The ratio never jumps and never leaves its range; after a time at the limit it
 * comes back at once instead of having wound up. */
static void test_drift_ctl_limits(void) {
    Plant  p;
    double last = 1.0, step_max = 0.0;
    plant_init(&p, 48000, 1024, -19500.0, 1.0, -300.0); /* needs a ratio of 1.0199 just to hold the level */
    for (int k = 0; k < 20 * 47; k++) {
        double ratio = plant_step(&p);
        step_max     = fmax(step_max, fabs(ratio - last));
        CHECK(ratio <= 1.0 + DRIFT_MAX_RATIO_DEV && ratio >= 1.0 - DRIFT_MAX_RATIO_DEV);
        last = ratio;
    }
    CHECK(step_max <= 0.01 * 1024 / 48000.0 * 1.000001); /* 1 % per second */
    CHECK(last > 1.0 + DRIFT_MAX_RATIO_DEV - 1e-6);
    CHECK(p.c.centre <= 5.0 / 48000.0);
    double centre = p.c.centre;
    plant_step(&p);
    CHECK(p.c.centre == centre); /* pushing further would be pointless */

    p.ppm = 0.0;
    plant_run(&p, 5.0);
    CHECK(fabs(p.c.ratio - 1.0) < 2.0 * ONE_CENT);
}

static void test_drift_ctl_events(void) {
    Plant p;
    plant_init(&p, 48000, 256, 800.0, 1.0, 0.0);
    plant_run(&p, 30.0);
    double feed = p.c.feed, level = p.c.level;

    /* The buffer ran dry and was filled again: the clocks are still known, and the
     * new level counts immediately. */
    drift_ctl_pause(&p.c);
    p.read -= 100.0;
    plant_step(&p);
    CHECK(fabs(p.c.feed - feed) < 1e-9);
    CHECK(fabs(p.c.level - level - 100.0) < 1.0);

    /* Skipped audio is gone at once, not when the average has noticed. */
    p.read += 100.0;
    drift_ctl_skipped(&p.c, 100);
    CHECK(fabs(p.c.level - level) < 1.0);

    /* Nothing of the old stream is left for a new one. */
    drift_ctl_reset(&p.c);
    CHECK(p.c.ratio == 1.0 && p.c.feed == 1.0 && p.c.centre == 0.0 && !p.c.level_known && !p.c.feed_known);
}

static void test_sample_from_float(void) {
    /* Clipped peaks must keep their sign. */
    CHECK(sample_from_float(1.0) == INT32_MAX);
    CHECK(sample_from_float(1.5f) == INT32_MAX);
    CHECK(sample_from_float(INFINITY) == INT32_MAX);
    CHECK(sample_from_float(-1.0) == INT32_MIN);
    CHECK(sample_from_float(-7.0f) == INT32_MIN);
    CHECK(sample_from_float(NAN) == 0);
    CHECK(sample_from_float(0.0) == 0);
    CHECK(sample_from_float(0.5) == 1 << 30);
    CHECK(sample_from_float(-0.5) == -(1 << 30));
}

/* ---------------------------------------------------------------------- */
/* Transparency                                                           */
/* ---------------------------------------------------------------------- */

#define TWO_PI 6.283185307179586

/* Worst error of the resampler for a pure tone, relative to its amplitude, in dB.
 * The clock error lets the read position pass through all phases between two
 * frames; the exact value at every position is known. */
static double src_tone_error(double cycles_per_frame, double ratio, int channels) {
    static int32_t in[256 * 3], out[3][256];
    int32_t       *outp[3] = {out[0], out[1], out[2]};
    const double   w = TWO_PI * cycles_per_frame, amp = 1e9;
    double         worst = 0.0, base = 0.0;
    uint64_t       pushed = 0;
    DriftSrc       s;
    drift_src_init(&s, channels);
    drift_src_set_ratio(&s, ratio);
    for (int block = 0; block < 60; block++) {
        while (drift_src_avail(&s) < drift_src_input_needed(&s, 256)) {
            for (int i = 0; i < 256; i++, pushed++) {
                for (int c = 0; c < channels; c++) in[i * channels + c] = (int32_t)lrint(amp * sin(w * (double)pushed + c));
            }
            drift_src_push(&s, in, 256);
        }
        double frac     = s.read_frac;
        size_t produced = 0;
        size_t consumed = drift_src_process(&s, outp, 256, &produced);
        CHECK(produced == 256);
        for (int i = 0; i < 256 && block > 0; i++) {
            for (int c = 0; c < channels; c++) {
                double e = fabs(out[c][i] - amp * sin(w * (base + frac + i / ratio) + c));
                if (e > worst) worst = e;
            }
        }
        base += (double)consumed;
    }
    drift_src_destroy(&s);
    return 20.0 * log10(worst / amp);
}

/* The treble used to pulsate at the rate at which the clocks drift: by 2 dB at
 * 20 kHz, at a sample rate of 44.1 kHz even by 6 dB. */
static void test_drift_src_transparent(void) {
    static const struct {
        double rate, freq, limit;
    } c[] = {{48000, 100, -96},   {48000, 1000, -96},  {48000, 5000, -96},  {48000, 10000, -96}, {48000, 14000, -75},
             {48000, 16000, -53}, {48000, 18000, -48}, {48000, 20000, -36}, {44100, 10000, -96}, {44100, 16000, -53},
             {44100, 18000, -37}, {44100, 20000, -19}, {96000, 20000, -96}, {192000, 40000, -96}};
    for (size_t i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
        for (int k = 0; k < 4; k++) {
            static const double ratio[] = {1.0005, 0.9995, 1.0031, 0.9969};
            CHECK(src_tone_error(c[i].freq / c[i].rate, ratio[k], 1 + k % 3) < c[i].limit);
        }
    }
}

/* What the filter gives up on is the range just below half the sample rate.  It
 * must not be amplified much, and a click, which contains all frequencies alike,
 * must not come out worse than from a plain windowed sinc (-15 dB). */
static void test_drift_src_full_band(void) {
    static int32_t in[1024], out[256];
    int32_t       *outp[1] = {out};
    double         loudest = 0.0, error = 0.0;
    size_t         produced;
    for (int k = 0; k < 64; k++) {
        /* A click at frame 100, seen from positions with this fraction. */
        double response[256];
        for (int t = 0; t < 1024; t++) in[t] = t == 100 ? 1000000000 : 0;
        DriftSrc s;
        drift_src_init(&s, 1);
        drift_src_set_ratio(&s, 1.0 + 1e-8);
        s.read_frac = (k + 0.5) / 64.0;
        drift_src_push(&s, in, 1024);
        drift_src_process(&s, outp, 256, &produced);
        drift_src_destroy(&s);
        for (int t = 0; t < 256; t++) response[t] = out[t] / 1e9;
        for (int i = 0; i < 400; i++) {
            /* Compare with the exact delay, frequency by frequency. */
            double w = TWO_PI * 0.5 * (i + 0.5) / 400.0, re = 0.0, im = 0.0, x = w * (100.0 - (k + 0.5) / 64.0);
            for (int t = 0; t < 256; t++) {
                re += response[t] * cos(w * t);
                im += response[t] * sin(w * t);
            }
            loudest = fmax(loudest, sqrt(re * re + im * im));
            error += (re - cos(x)) * (re - cos(x)) + (im - sin(x)) * (im - sin(x));
        }
    }
    CHECK(20.0 * log10(loudest) < 3.5);
    CHECK(10.0 * log10(error / (64 * 400)) < -15.0);
}

/* With a late packet the last frames of a block lack lookahead.  Treble used to
 * come out amplified by up to 36 dB there. */
static void test_drift_src_missing_lookahead(void) {
    static const struct {
        double freq;
        double limit[DRIFT_SRC_LOOKAHEAD + 1]; /* by frames missing */
    } c[] = {{1000, {-96, -76, -75, -72, -70, -65, -58, -47, -24}},
             {5000, {-96, -77, -75, -72, -69, -64, -58, -47, -16}},
             {10000, {-96, -75, -73, -69, -67, -63, -56, -45, -6}},
             {15000, {-64, -43, -41, -39, -35, -31, -25, -15, 10}}};
    for (size_t i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
        const double w = TWO_PI * c[i].freq / 48000.0;
        for (int missing = 0; missing <= DRIFT_SRC_LOOKAHEAD; missing++) {
            double worst = 0.0;
            for (int k = 0; k < 64; k++) {
                static int32_t in[512], out[256];
                int32_t       *outp[1]  = {out};
                size_t         produced = 0;
                DriftSrc       s;
                for (int t = 0; t < 512; t++) in[t] = (int32_t)lrint(5e8 * sin(w * t + k));
                drift_src_init(&s, 1);
                drift_src_set_ratio(&s, 1.0001);
                s.read_frac = k / 64.0;
                drift_src_push(&s, in, drift_src_input_needed(&s, 256) - (size_t)missing);
                drift_src_process(&s, outp, 256, &produced);
                CHECK(produced == 256);
                for (int t = 64; t < 256; t++) {
                    double e = fabs(out[t] - 5e8 * sin(w * (k / 64.0 + t / 1.0001) + k));
                    if (e > worst) worst = e;
                }
                drift_src_destroy(&s);
            }
            CHECK(20.0 * log10(worst / 5e8) < c[i].limit[missing]);
        }
    }
}

/* A new stream must not contain anything of the old one. */
static void test_drift_src_reset_forgets(void) {
    static int32_t loud[2048], quiet[512], out[256];
    int32_t       *outp[1] = {out};
    size_t         produced;
    DriftSrc       s;
    for (int i = 0; i < 2048; i++) loud[i] = 1000000000;
    drift_src_init(&s, 1);
    for (int i = 0; i < 6; i++) {
        drift_src_push(&s, loud, 2048);
        for (int k = 0; k < 7; k++) drift_src_process(&s, outp, 256, &produced);
    }
    drift_src_reset(&s);
    drift_src_set_ratio(&s, 1.001);
    drift_src_push(&s, quiet, 512);
    drift_src_process(&s, outp, 256, &produced);
    CHECK(produced == 256);
    for (int i = 0; i < 256; i++) CHECK(out[i] == 0);
    drift_src_destroy(&s);
}

/* Amplitude of the component with that many cycles per frame. */
static double component(const int32_t *x, int n, double cycles) {
    double re = 0.0, im = 0.0;
    for (int i = 0; i < n; i++) {
        re += x[i] * cos(TWO_PI * cycles * i);
        im += x[i] * sin(TWO_PI * cycles * i);
    }
    return 2.0 * sqrt(re * re + im * im) / n;
}

/* 16 bits: a quiet tone used to come with harmonics almost as loud as itself. */
static void test_sample_reduce(void) {
    enum { N = 1 << 17 };
    int32_t *in = (int32_t *)malloc(N * sizeof(int32_t)), *out = (int32_t *)malloc(N * sizeof(int32_t));
    CHECK(in && out);
    if (!in || !out) return;
    static const int bits[] = {16, 18, 20};
    uint32_t         state  = 1;
    for (size_t b = 0; b < 3; b++) {
        const double step = (double)(1u << (32 - bits[b])), cycles = 1024.0 / N;
        double       sum = 0.0, power = 0.0;
        for (int i = 0; i < N; i++) in[i] = (int32_t)lrint(step * sin(TWO_PI * cycles * i));
        sample_reduce(in, out, N, bits[b], &state);
        for (int i = 0; i < N; i++) {
            double e = (double)out[i] - (double)in[i];
            CHECK(((uint32_t)out[i] & (0xFFFFFFFFu >> bits[b])) == 0);
            CHECK(fabs(e) <= 1.5 * step);
            sum += e;
            power += e * e;
        }
        CHECK(fabs(component(out, N, cycles) / step - 1.0) < 0.02);
        for (int h = 2; h < 12; h++) CHECK(component(out, N, h * cycles) < 0.012 * step);
        CHECK(fabs(sum / N) < 0.01 * step);
        CHECK(fabs(power / N / (step * step) - 0.25) < 0.01);

        /* What fits already is not touched, silence least of all. */
        for (int i = 0; i < N; i++) in[i] = (int32_t)(rnd() & ~(0xFFFFFFFFu >> bits[b]));
        sample_reduce(in, out, N, bits[b], &state);
        CHECK(memcmp(in, out, N * sizeof(int32_t)) == 0);
        /* No wrap-around at full scale, also in place. */
        for (int i = 0; i < N; i++) in[i] = i % 2 ? INT32_MAX : INT32_MIN;
        sample_reduce(in, in, N, bits[b], &state);
        for (int i = 0; i < N; i++) CHECK(i % 2 ? in[i] > 2147000000 : in[i] < -2147000000);
    }
    free(in);
    free(out);
}

/* A lost packet is replaced by what would have come next, without a click on
 * either side; everything else stays untouched. */
static void test_plc_continues_waveform(void) {
    enum { N = 128, LOST = 40 };
    static PlcState p;
    static int32_t  x[60 * N * 2], y[60 * N * 2];
    for (int i = 0; i < 60 * N; i++) {
        double t         = i / 48000.0, v = 0.0;
        for (int h = 1; h < 12; h++) v += sin(TWO_PI * 210.0 * h * t + h) / h;
        x[2 * i]     = (int32_t)(v * 4e8);
        x[2 * i + 1] = (int32_t)(v * -1e8);
    }
    /* The highest sample rate must not run out of history (the audio is then the
     * same waveform, only faster, and so is the time after a gap that is blended). */
    for (int mode = 0; mode < 4; mode++) {
        int enabled = mode % 2, rate = mode < 2 ? 48000 : 384000, blend = rate / 500;
        for (int gap = 1; gap <= 3; gap++) {
            plc_init(&p, 2, (unsigned)rate, enabled);
            memcpy(y, x, sizeof(y));
            for (int k = 0; k < 60; k++) {
                if (k >= LOST && k < LOST + gap) plc_conceal(&p, N, y + k * N * 2);
                else plc_observe_packet(&p, y + k * N * 2, N);
            }
            double error = 0.0, power = 0.0, jump = 0.0, step = 0.0;
            for (int i = 0; i < 60 * N * 2; i++) {
                int    in_gap = i >= LOST * N * 2 && i < (LOST + gap) * N * 2;
                double e      = (double)y[i] - x[i];
                if (in_gap) {
                    error += e * e;
                    power += (double)x[i] * x[i];
                }
                /* Only the first 2 ms after a gap are blended. */
                else if (!enabled || i < LOST * N * 2 || i >= ((LOST + gap) * N + blend) * 2) CHECK(e == 0.0);
                if (i >= 2) {
                    jump = fmax(jump, fabs((double)y[i] - y[i - 2]));
                    step = fmax(step, fabs((double)x[i] - x[i - 2]));
                }
            }
            if (enabled) CHECK(error < 0.01 * power && jump < 1.1 * step);
            else CHECK(error == power);
        }
    }

    /* A long gap ends in silence, and the audio after it fades in. */
    plc_init(&p, 2, 48000, 1);
    memcpy(y, x, sizeof(y));
    for (int k = 0; k < 20; k++) plc_observe_packet(&p, y + k * N * 2, N);
    for (int k = 20; k < 30; k++) plc_conceal(&p, N, y + k * N * 2);
    for (int i = 28 * N * 2; i < 30 * N * 2; i++) CHECK(y[i] == 0);
    plc_observe_packet(&p, y + 30 * N * 2, N);
    CHECK(abs(y[30 * N * 2]) < 20000000 && y[30 * N * 2 + 200] == x[30 * N * 2 + 200]);

    /* Nothing of an old stream in a new one. */
    plc_reset(&p);
    plc_conceal(&p, N, y);
    for (int i = 0; i < N * 2; i++) CHECK(y[i] == 0);
    /* Muted: no old audio either, and a gap without room still fades in. */
    for (int k = 0; k < 20; k++) plc_observe_packet(&p, x + k * N * 2, N);
    plc_mute(&p);
    plc_conceal(&p, N, y);
    for (int i = 0; i < N * 2; i++) CHECK(y[i] == 0);
}

int main(void) {
    test_config_client_name();
    test_config_validation();
    test_header();
    test_pcm_roundtrip();
    test_pcm_invalid();
    test_fec();
    test_fec_reorder_and_flush();
    test_fec_sequence_wrap();
    test_fec_short_oversized();
    test_plc();
    test_plc_history();
    test_ringbuffer();
    test_udp_chunk_plan();
    test_drift_src();
    test_drift_src_fidelity();
    test_fec_emits_in_order_immediately();
    test_rx_seq();
    test_burst_est();
    test_rate_estimator();
    test_rate_estimator_dropouts();
    test_drift_ctl_follows_clock();
    test_drift_ctl_corrects_level();
    test_drift_ctl_trim_curve();
    test_drift_ctl_ignores_bad_clocks();
    test_drift_ctl_limits();
    test_drift_ctl_events();
    test_sample_from_float();
    test_drift_src_transparent();
    test_drift_src_full_band();
    test_drift_src_missing_lookahead();
    test_drift_src_reset_forgets();
    test_sample_reduce();
    test_plc_continues_waveform();

    printf("unit tests: %d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
