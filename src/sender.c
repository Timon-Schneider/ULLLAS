/*
 * Sender: the audio callback packs and sends UDP packets directly.  There is no
 * userland ring buffer and semaphore in between, which removes a thread hop's
 * worth of jitter on every audio period.
 */

#include "stream.h"

#include "atomics.h"
#include "audio.h"
#include "network.h"
#include "peak.h"
#include "platform.h"
#include "rt_thread.h"
#include "status.h"

#ifdef ULLLAS_TEST_BACKEND
#include "test_report.h"
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    UdpSender        tx;
    int              channels;
    int              verbose;
    volatile int32_t peak_level; /* written by the audio callback; stale is OK */
} SenderState;

static int sender_callback(const int32_t *const *inputs, int32_t *const *outputs, int nframes, void *userdata) {
    SenderState *st = (SenderState *)userdata;
    (void)outputs;

    /* The hottest path in the program: pack and sendto, in the audio
     * driver's real-time thread. No locks, no allocations, no I/O. */
    udp_sender_send_planar(&st->tx, inputs, st->channels, nframes);

    if (st->verbose) {
        int32_t peak = 0;
        for (int ch = 0; ch < st->channels; ch++) {
            int32_t p = peak_of(inputs[ch], (size_t)nframes);
            if (p > peak) peak = p;
        }
        st->peak_level = peak;
    }
    return 0;
}

static TxReport sender_report(const SenderState *st) {
    return (TxReport){.frames  = st->tx.total_frames_tx,
                      .packets = st->tx.total_packets_tx,
                      .errors  = st->tx.total_send_errors,
                      .parity  = st->tx.total_fec_parity_tx,
                      .peak    = st->peak_level};
}

int run_sender(const Config *cfg) {
    SenderState st;
    Status      status;
    TxReport    report;
    int         result = -1, net_up = 0;
    memset(&st, 0, sizeof(st));
    st.channels = cfg->in_channel_count;
    st.verbose  = cfg->verbose ? 1 : 0;

    AudioBackend *audio = audio_backend_create(cfg->backend, cfg->client_name);
    if (!audio) return -1;

    if (audio->vtable->init(audio, cfg->device_name, cfg->sample_rate, st.channels, 0, cfg->in_channel_map, NULL,
                            (int)cfg->buffer_size, sender_callback, &st) != 0) {
        fprintf(stderr, "Failed to init audio\n");
        goto cleanup;
    }
    int buffer_size = audio->buffer_size;
    int sample_rate = (int)audio->sample_rate;
    status_init(&status, cfg, st.channels, sample_rate, buffer_size);

    if (udp_sender_init(&st.tx, cfg->target_addr, cfg->port, cfg->iface_addr, cfg->use_multicast, sample_rate,
                        st.channels, (int)cfg->bit_depth, buffer_size, (int)cfg->fec_group_size) != 0) {
        fprintf(stderr, "Failed to init network sender\n");
        goto cleanup;
    }

    net_up = 1;

    /* Audio callback is about to start running. Lock memory before that. */
    rt_lock_memory();

    if (audio->vtable->start(audio) != 0) {
        fprintf(stderr, "Failed to start audio\n");
        goto cleanup;
    }
#ifdef ULLLAS_TEST_BACKEND
    test_mark_ready();
#endif

    /* The main thread just prints the status and sleeps; the audio callback owns
     * the hot path. */
    status_sender_ready(&status);
    while (app_should_run() && !ATOMIC_LOAD_INT(&audio->needs_restart)) {
        main_sleep_ms(200);
        if (!status_due(&status)) continue;
        report = sender_report(&st);
        status_sender(&status, &report);
    }
    report = sender_report(&st);
    status_sender_final(&status, &report);

    result = ATOMIC_LOAD_INT(&audio->needs_restart) ? RUN_RESTART : 0;
    fprintf(stderr, "\nShutting down sender...\n");
    audio->vtable->stop(audio);

cleanup:
    /* The device goes first: its callback uses the socket. */
    audio->vtable->destroy(audio);
    free(audio);
    if (net_up) udp_sender_destroy(&st.tx);
    return result;
}
