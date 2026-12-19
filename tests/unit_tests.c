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
#include "udp_chunk.h"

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
    h.flags          = PCM_FLAG_PARITY | PCM_FLAG_TIMED;
    h.fec_group_size = 5;
    h.sender_period  = 128;
    h.tx_time_us     = 1234;

    uint8_t buf[PCM_HEADER_SIZE];
    pcm_header_write(buf, &h);
    CHECK(buf[0] == 'U' && buf[1] == 'L' && buf[2] == 'L' && buf[3] == 'C');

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
    CHECK(r.sender_period == h.sender_period);
    CHECK(r.tx_time_us == h.tx_time_us);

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

                /* Direct float<->wire path produces the same payload and normalized samples. */
                if (ch <= 4 && frames <= 128) {
                    float **fplanar = (float **)calloc((size_t)ch, sizeof(float *));
                    float *finter = (float *)calloc(n, sizeof(float));
                    uint8_t *fpacked = (uint8_t *)malloc(n * bps);
                    CHECK(fplanar && finter && fpacked);
                    if (fplanar && finter && fpacked) {
                        for (int c = 0; c < ch; c++) {
                            fplanar[c] = (float *)malloc((size_t)frames * sizeof(float));
                            for (int fi = 0; fi < frames; fi++) {
                                double fv = (double)inter[(size_t)fi * (size_t)ch + c] / 2147483648.0;
                                fplanar[c][fi] = (float)fv;
                            }
                        }
                        size_t fgot =
                            pcm_pack_float_planar((const float *const *)fplanar, ch, frames, bits, fpacked, n * bps);
                        CHECK(fgot == n * bps);
                        CHECK(pcm_pack_float_planar((const float *const *)fplanar, ch, frames, bits, fpacked,
                                                    n * bps - 1) == 0);
                        CHECK(pcm_unpack_interleaved_float(fpacked, fgot, ch, bits, finter, frames) ==
                              (size_t)frames);
                        for (size_t k = 0; k < n; k++) {
                            float expect = (float)((double)out[k] / 2147483648.0);
                            CHECK(fabsf(finter[k] - expect) < 1e-6f);
                        }
                        for (int c = 0; c < ch; c++) free(fplanar[c]);
                    }
                    free(fplanar);
                    free(finter);
                    free(fpacked);
                }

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

static void fec_capture_cb(uint32_t seq, uint16_t num_samples, const uint8_t *payload, int recovered,
                           uint64_t timestamp, int have_timestamp, void *ud) {
    FecCapture *c = (FecCapture *)ud;
    (void)timestamp;
    (void)have_timestamp;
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
            fec_rx_process(&rx, (uint32_t)i, 0, 128, (uint32_t)i * 128u, 1, data[i], psize, fec_capture_cb, &cap);
        }
        fec_rx_process(&rx, 4, 1, 128, 4 * 128u, 1, parity, psize, fec_capture_cb, &cap);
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
        fec_rx_process(&rx, 0, 0, 128, 0 * 128u, 1, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 3, 0, 128, 3 * 128u, 1, data[3], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 4, 1, 128, 4 * 128u, 1, parity, psize, fec_capture_cb, &cap);
        /* Recovery is ambiguous until the window advances; the next group's
         * first packet flushes the incomplete group as two NULL slots. */
        fec_rx_process(&rx, 5, 0, 128, 5 * 128u, 1, data[0], psize, fec_capture_cb, &cap);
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
        fec_rx_process(&rx, 0, 0, 128, 0 * 128u, 1, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 0, 0, 128, 0 * 128u, 1, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 1, 0, 128, 1 * 128u, 1, data[1], 4, fec_capture_cb, &cap); /* truncated */
        fec_rx_process(&rx, 2, 0, 128, 2 * 128u, 1, data[2], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 3, 0, 128, 3 * 128u, 1, data[3], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 4, 1, 128, 4 * 128u, 1, parity, psize, fec_capture_cb, &cap);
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
        fec_rx_process(&rx, 0, 0, 128, 0 * 128u, 1, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 0x10000000u, 0, 128, 0x10000000u * 128u, 1, data[1], psize, fec_capture_cb, &cap);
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
        fec_rx_process(&rx, 0xFFFFFFFFu, 0, 128, 0xFFFFFFFFu * 128u, 1, &one, 1, fec_capture_cb, &cap);
        fec_rx_process(&rx, 0u, 0, 128, 0u * 128u, 1, &one, 1, fec_capture_cb, &cap);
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
        fec_rx_process(&rx, 0, 0, 128, 0 * 128u, 1, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 1, 0, 128, 1 * 128u, 1, data[1], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 3, 0, 128, 3 * 128u, 1, data[3], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 4, 1, 128, 4 * 128u, 1, parity, psize, fec_capture_cb, &cap);
        CHECK(cap.calls == 4);
        CHECK(cap.recovered == 1);
        CHECK(cap.seq[2] == 2);
        CHECK(cap.rec[2] == 1);
        CHECK(memcmp(cap.payload[2], data[2], psize) == 0);
        fec_rx_process(&rx, 2, 0, 128, 2 * 128u, 1, data[2], psize, fec_capture_cb, &cap);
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
        fec_rx_process(&rx, 0, 0, 128, 0 * 128u, 1, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 1, 0, 128, 1 * 128u, 1, data[1], psize, fec_capture_cb, &cap);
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
        fec_rx_process(&rx, 0, 0, 128, 0 * 128u, 1, data[0], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 0x10000000u, 0, 128, 0x10000000u * 128u, 1, data[1], psize, fec_capture_cb, &cap);
        fec_rx_process(&rx, 0x10000001u, 0, 128, 0x10000001u * 128u, 1, data[2], psize, fec_capture_cb, &cap);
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
    fec_rx_process(&rx, 0xFFFFFFFFu, 0, 128, 0xFFFFFFFFu * 128u, 1, a, psize, fec_capture_cb, &cap);
    fec_rx_process(&rx, 0u, 0, 128, 0u * 128u, 1, b, psize, fec_capture_cb, &cap);
    fec_rx_process(&rx, 1u, 1, 128, 1u * 128u, 1, parity, psize, fec_capture_cb, &cap);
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
    fec_rx_process(&rx, 0, 0, 128, 0 * 128u, 1, data[0], psize, fec_capture_cb, &cap);
    fec_rx_process(&rx, 1, 0, 128, 1 * 128u, 1, data[1], psize, fec_capture_cb, &cap);
    fec_rx_process(&rx, 2, 0, 128, 2 * 128u, 1, data[2], 3, fec_capture_cb, &cap); /* short */
    fec_rx_process(&rx, 3, 0, 128, 3 * 128u, 1, payload32, sizeof(payload32), fec_capture_cb, &cap); /* oversized */
    fec_rx_process(&rx, 4, 1, 128, 4 * 128u, 1, parity, psize, fec_capture_cb, &cap);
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
    fec_rx_process(&rx2, 0, 0, 128, 0, 1, data[0], psize, fec_capture_cb, &cap2);
    fec_rx_process(&rx2, 1, 0, 64, 128, 1, data[1], psize, fec_capture_cb, &cap2);
    fec_rx_process(&rx2, 2, 0, 96, 256, 1, data[2], psize, fec_capture_cb, &cap2);
    fec_rx_process(&rx2, 3, 0, 64, 384, 1, data[3], psize, fec_capture_cb, &cap2);
    fec_rx_process(&rx2, 4, 1, 64, 512, 1, parity, psize, fec_capture_cb, &cap2);
    CHECK(cap2.calls == 4);
    CHECK(cap2.nulls == 0);
    fec_rx_destroy(&rx2);

    /* Dynamic payload sizing learns the sender packet size and rejects
     * inconsistent/mismatched packets instead of corrupting a group. */
    FecRxState rxd;
    FecCapture capd;
    uint8_t d4[4][16];
    uint8_t p4[16];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 16; j++) d4[i][j] = (uint8_t)(i * 13 + j + 3);
    for (int j = 0; j < 16; j++) p4[j] = (uint8_t)(d4[0][j] ^ d4[1][j] ^ d4[2][j] ^ d4[3][j]);
    CHECK(fec_rx_init_dynamic(&rxd, 4, 64) == 0);
    memset(&capd, 0, sizeof(capd));
    capd.copy_len = 16;
    fec_rx_process(&rxd, 0, 0, 128, 0, 1, d4[0], 16, fec_capture_cb, &capd);
    fec_rx_process(&rxd, 1, 0, 128, 128, 1, d4[1], 15, fec_capture_cb, &capd); /* inconsistent size */
    fec_rx_process(&rxd, 2, 0, 128, 256, 1, d4[2], 16, fec_capture_cb, &capd);
    fec_rx_process(&rxd, 3, 0, 128, 384, 1, d4[3], 16, fec_capture_cb, &capd);
    fec_rx_process(&rxd, 4, 1, 128, 512, 1, p4, 16, fec_capture_cb, &capd);
    CHECK(capd.calls == 4);
    CHECK(capd.recovered == 1);
    CHECK(capd.nulls == 0);
    fec_rx_destroy(&rxd);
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

    CHECK(rb_write_interleaved(&rb, a, 3) == 3);
    rb_reset(&rb);
    CHECK(rb_available_read_frames(&rb) == 0);

    /* Full-buffer clamping and partial reads. */
    CHECK(rb_write_interleaved(&rb, a, 8) == 8);
    CHECK(rb_write_interleaved(&rb, a, 1) == 0);
    CHECK(rb_available_write_frames(&rb) == 0);
    CHECK(rb_read_interleaved(&rb, b, 5) == 5);
    CHECK(rb_available_read_frames(&rb) == 3);
    CHECK(rb_read_interleaved(&rb, b, 20) == 3);
    CHECK(rb_available_read_frames(&rb) == 0);
    CHECK(rb_available_write_frames(&rb) == 8);

    /* Consumer-side peek/commit and absolute read-pointer adjustment used by
     * the receiver resampler/clock loop. */
    RingBuffer peekrb;
    CHECK(rb_init(&peekrb, 8, 2) == 0);
    CHECK(rb_write_interleaved(&peekrb, a, 6) == 6);
    const int32_t *peek = NULL;
    size_t lin = rb_peek_read(&peekrb, &peek);
    CHECK(lin == 6 && peek != NULL && peek[0] == a[0] && peek[11] == a[11]);
    rb_commit_read_frames(&peekrb, 2);
    CHECK(rb_available_read_frames(&peekrb) == 4);
    uint64_t r_before = rb_read_frames_total(&peekrb);
    CHECK(rb_adjust_read_frames(&peekrb, -2) == -2);
    CHECK(rb_read_frames_total(&peekrb) == r_before - 2);
    CHECK(rb_adjust_read_frames(&peekrb, 1000) == 6);
    CHECK(rb_available_read_frames(&peekrb) == 0);
    /* set_read clamps to [write - capacity, write]. */
    uint64_t w_total = rb_write_frames_total(&peekrb);
    CHECK(rb_set_read_frames(&peekrb, 0) == (w_total > 8 ? w_total - 8 : 0));
    CHECK(rb_available_read_frames(&peekrb) == (w_total > 8 ? 8 : w_total));
    rb_reset(&peekrb);
    CHECK(rb_available_read_frames(&peekrb) == 0);
    rb_destroy(&peekrb);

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

static void fill_float_sine(float *buf, int frames, int channels, double freq, double rate, double amp) {
    for (int i = 0; i < frames; i++) {
        for (int c = 0; c < channels; c++) {
            double f = freq * (double)(c + 1);
            buf[i * channels + c] =
                (float)(sin(2.0 * 3.14159265358979323846 * f * (double)i / rate) * amp);
        }
    }
}

static void test_drift_src(void) {
    DriftSrc s;
    CHECK(drift_src_init_ex(&s, 2, 1.0, 32) == 0);
    CHECK(drift_src_inpsize(&s) == 64);
    drift_src_prefill(&s);
    double d0 = drift_src_inpdist(&s);
    CHECK(fabs(d0) < 0.01);

    enum { IN_FRAMES = 2048, OUT_FRAMES = 256 };
    float *in  = (float *)calloc((size_t)IN_FRAMES * 2u, sizeof(float));
    float *out = (float *)calloc((size_t)OUT_FRAMES * 2u, sizeof(float));
    CHECK(in && out);
    if (!in || !out) {
        free(in);
        free(out);
        drift_src_destroy(&s);
        return;
    }
    fill_float_sine(in, IN_FRAMES, 2, 997.0, 48000.0, 0.25);

    /* Unity ratio consumes/produces exactly and keeps both channels alive. */
    const float *ip = in;
    unsigned     ic = IN_FRAMES;
    float       *op = out;
    unsigned     oc = OUT_FRAMES;
    drift_src_process(&s, &ip, &ic, &op, &oc);
    CHECK(oc == 0);
    CHECK(ic < IN_FRAMES);
    double energy0 = 0.0, energy1 = 0.0;
    for (int i = 0; i < OUT_FRAMES; i++) {
        energy0 += fabs(out[i * 2]);
        energy1 += fabs(out[i * 2 + 1]);
    }
    CHECK(energy0 > 1.0 && energy1 > 1.0);

    /* Starvation (NULL input) must produce silence, not stale data. */
    float *zero_out = (float *)calloc((size_t)128 * 2u, sizeof(float));
    CHECK(zero_out != NULL);
    if (zero_out) {
        for (int i = 0; i < 128 * 2; i++) zero_out[i] = 9.0f;
        const float *zinp = NULL;
        unsigned     zinc = 512;
        float       *zop  = zero_out;
        unsigned     zoc  = 128;
        drift_src_process(&s, &zinp, &zinc, &zop, &zoc);
        CHECK(zoc == 0);
        /* The filter history may ring for its half-length, then silence must
         * be exact (no stale sample replay). */
        for (int i = 64 * 2; i < 128 * 2; i++) CHECK(zero_out[i] == 0.0f);
        free(zero_out);
    }

    /* Non-unity ratios steer phase and keep bounded non-silent output. */
    float *ratio_out = (float *)calloc((size_t)512 * 2u, sizeof(float));
    CHECK(ratio_out != NULL);
    if (ratio_out) {
        int lags[] = {0, -1, 1};
        for (int li = 0; li < 3; li++) {
            double r = li == 0 ? 1.0 : (li == 1 ? 1.002 : 0.998);
            drift_src_prefill(&s);
            drift_src_set_ratio(&s, r);
            const float *rip = in;
            unsigned     ric = IN_FRAMES;
            float       *rop = ratio_out;
            unsigned     roc = 512;
            drift_src_process(&s, &rip, &ric, &rop, &roc);
            CHECK(roc == 0);
            double dot = 0.0, na = 0.0, nb = 0.0;
            for (int i = 200; i < 400; i++) {
                int idx = i + lags[li];
                double a = idx >= 0 && idx < IN_FRAMES ? (double)in[idx * 2] : 0.0;
                double b = (double)ratio_out[i * 2];
                dot += a * b;
                na += a * a;
                nb += b * b;
            }
            double corr = dot / (sqrt(na * nb) + 1e-18);
            CHECK(corr > 0.97);
        }
        free(ratio_out);
    }

    drift_src_set_ratio(&s, 1.0);
    drift_src_set_rrfilt(&s, 100.0);
    CHECK(drift_src_inpdist(&s) > -1000.0 && drift_src_inpdist(&s) < 1000.0);
    free(in);
    free(out);
    drift_src_destroy(&s);
}

static void test_drift_src_fidelity(void) {
    static const double ratios[] = {1.0, 1.0002, 0.9998};
    enum { N = 4096, OUTN = 512 };
    float *in  = (float *)calloc(N, sizeof(float));
    float *out = (float *)calloc(OUTN, sizeof(float));
    CHECK(in && out);
    if (!in || !out) {
        free(in);
        free(out);
        return;
    }
    fill_float_sine(in, N, 1, 1000.0, 48000.0, 0.5);

    for (size_t ri = 0; ri < sizeof(ratios) / sizeof(ratios[0]); ri++) {
        DriftSrc s;
        CHECK(drift_src_init_ex(&s, 1, 1.0, 32) == 0);
        drift_src_prefill(&s);
        drift_src_set_ratio(&s, ratios[ri]);

        const float *ip = in;
        unsigned     ic = N;
        float       *op = out;
        unsigned     oc = OUTN;
        drift_src_process(&s, &ip, &ic, &op, &oc);
        CHECK(oc == 0);
        CHECK(ic < N);

        double dot = 0.0, na = 0.0, nb = 0.0;
        for (int i = 100; i < 400; i++) {
            double a = (double)in[i];
            double b = (double)out[i];
            dot += a * b;
            na += a * a;
            nb += b * b;
        }
        double corr = dot / (sqrt(na * nb) + 1e-18);
        CHECK(corr > 0.995);
        drift_src_destroy(&s);
    }

    /* A single-packet jitter cushion must be enough to produce a full block
     * at legal drift ratios (no extrapolated future frames needed if enough
     * input is supplied; the resampler reports its exact input distance). */
    for (double ratio = 0.998; ratio <= 1.0021; ratio += 0.002) {
        DriftSrc s;
        CHECK(drift_src_init_ex(&s, 1, 1.0, 16) == 0);
        drift_src_prefill(&s);
        drift_src_set_ratio(&s, ratio);
        const float *ip = in;
        unsigned     ic = 512;
        float       *op = out;
        unsigned     oc = 256;
        drift_src_process(&s, &ip, &ic, &op, &oc);
        CHECK(oc == 0);
        double e = 0.0;
        for (int i = 0; i < 256; i++) e += fabs(out[i]);
        CHECK(e > 0.0);
        drift_src_destroy(&s);
    }

    /* Large blocks and multiple channels work without starvation. */
    {
        DriftSrc big;
        CHECK(drift_src_init_ex(&big, 2, 1.0, 48) == 0);
        drift_src_prefill(&big);
        float *bin = (float *)calloc((size_t)4096 * 2u, sizeof(float));
        float *bout = (float *)calloc((size_t)2048 * 2u, sizeof(float));
        CHECK(bin && bout);
        if (bin && bout) {
            fill_float_sine(bin, 4096, 2, 440.0, 48000.0, 0.25);
            drift_src_set_ratio(&big, 1.0015);
            const float *ip = bin;
            unsigned     ic = 4096;
            float       *op = bout;
            unsigned     oc = 2048;
            drift_src_process(&big, &ip, &ic, &op, &oc);
            CHECK(oc == 0);
            double el = 0.0, er = 0.0;
            for (int i = 0; i < 2048; i++) {
                el += fabs(bout[i * 2]);
                er += fabs(bout[i * 2 + 1]);
            }
            CHECK(el > 1.0 && er > 1.0);
            CHECK(drift_src_inpdist(&big) > -1000.0 && drift_src_inpdist(&big) < 1000.0);
        }
        free(bin);
        free(bout);
        drift_src_destroy(&big);
    }

    free(in);
    free(out);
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

    printf("unit tests: %d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
