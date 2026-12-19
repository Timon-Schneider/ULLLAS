/*
 * libFuzzer target for the portable ULLLAS packet/DSP code.
 *
 * Build with:
 *   cmake -S . -B build-fuzz -DULLLAS_BUILD_TESTS=ON \
 *         -DULLLAS_BUILD_FUZZERS=ON -DCMAKE_C_COMPILER=clang
 *   cmake --build build-fuzz --target ulllas_fuzz_protocol
 *   ./build-fuzz/ulllas_fuzz_protocol -max_total_time=60
 */

#include "drift_src.h"
#include "fec.h"
#include "pcm_proto.h"
#include "plc.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static void discard_emit(uint32_t seq, uint16_t num_samples, const uint8_t *payload, int recovered,
                         uint64_t timestamp, int have_timestamp, void *ud) {
    (void)seq;
    (void)num_samples;
    (void)payload;
    (void)recovered;
    (void)timestamp;
    (void)have_timestamp;
    (void)ud;
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    if (size < PCM_HEADER_SIZE) return 0;

    /* Half the inputs keep the natural magic (most will fail), half get a
     * forced good magic so the deeper paths are exercised too. */
    uint8_t hdr[PCM_HEADER_SIZE];
    memcpy(hdr, data, sizeof(hdr));
    if (size & 1u) le_u32_write(hdr, PCM_PROTO_MAGIC);

    PcmHeader h;
    if (!pcm_header_read(hdr, &h)) return 0;

    int channels = h.channels ? (int)h.channels : 1;
    if (channels > 16) channels = 16;

    int bits = 32;
    if (h.bit_depth == 16 || h.bit_depth == 24 || h.bit_depth == 32) bits = h.bit_depth;

    size_t frame_size = (size_t)pcm_bytes_per_sample(bits) * (size_t)channels;
    size_t max_frames = frame_size ? (size - PCM_HEADER_SIZE) / frame_size : 0;
    if (max_frames > 8192) max_frames = 8192;
    if (max_frames < 1) max_frames = 1;

    int32_t *out = (int32_t *)calloc(max_frames * (size_t)channels, sizeof(int32_t));
    int32_t *conceal = (int32_t *)calloc(max_frames * (size_t)channels, sizeof(int32_t));
    int32_t *src = (int32_t *)calloc(256 * (size_t)channels, sizeof(int32_t));
    float *srcf = (float *)calloc(1024 * (size_t)channels, sizeof(float));
    float *outf = (float *)calloc(128 * (size_t)channels, sizeof(float));
    if (!out || !conceal || !src || !srcf || !outf) {
        free(out);
        free(conceal);
        free(src);
        free(srcf);
        free(outf);
        return 0;
    }

    size_t got = pcm_unpack_interleaved(data + PCM_HEADER_SIZE, size - PCM_HEADER_SIZE, channels, bits, out,
                                        (int)max_frames);

    PlcState plc;
    plc_init(&plc, channels, 48000, (int)(data[0] & 1u));
    if (got > 0) plc_observe_packet(&plc, out, (int)got);
    size_t conceal_frames = got ? got : 1;
    if (conceal_frames > max_frames) conceal_frames = max_frames;
    plc_conceal(&plc, conceal_frames, conceal);

    size_t payload_len = size - PCM_HEADER_SIZE;
    const uint8_t *payload = data + PCM_HEADER_SIZE;
    size_t psize = payload_len ? (payload_len > 64 ? 64 : payload_len) : 1;
    int group = 2 + (int)(data[1] % 15);
    FecRxState rx;
    if (fec_rx_init_dynamic(&rx, group, 64) == 0) {
        fec_rx_process(&rx, h.seq, (h.flags & PCM_FLAG_PARITY) ? 1 : 0, h.num_samples, h.timestamp, 1, payload,
                       payload_len, discard_emit, NULL);
        fec_rx_process(&rx, h.seq + 1u, 0, h.num_samples, h.timestamp + h.num_samples, 1, payload, payload_len,
                       discard_emit, NULL);
        fec_rx_flush(&rx, discard_emit, NULL);
        fec_rx_destroy(&rx);
    }

    DriftSrc src_state;
    if (drift_src_init_ex(&src_state, channels, 1.0, 32) == 0) {
        drift_src_prefill(&src_state);
        size_t push_frames = got < 512 ? got : 512;
        for (size_t i = 0; i < push_frames * (size_t)channels; i++) {
            srcf[i] = (float)((double)out[i] / 2147483648.0);
        }
        drift_src_set_ratio(&src_state, 0.99 + (double)(data[0] % 21) / 1000.0);
        const float *inp = srcf;
        unsigned inc = (unsigned)push_frames;
        float *op = outf;
        unsigned oc = 128u;
        if (push_frames > 0) drift_src_process(&src_state, &inp, &inc, &op, &oc);
        (void)src;
        drift_src_destroy(&src_state);
    }

    free(out);
    free(conceal);
    free(src);
    free(srcf);
    free(outf);
    return 0;
}
