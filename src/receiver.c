/*
 * Receiver: a network thread (rx_stream.c) writes to the jitter buffer, the
 * audio callback in this file plays from it.  Status printing happens on the
 * main thread, which sleeps between reports.
 */

#include "receiver.h"
#include "stream.h"

#include "atomics.h"
#include "audio.h"
#include "platform.h"
#include "rt_thread.h"
#include "status.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ----------------------------------------------------------------------
 *  Audio callback
 * ---------------------------------------------------------------------- */

#ifdef ULLLAS_TEST_BACKEND
static void add_telemetry(Receiver *r, const JbBlock *b) {
    double   arrival;
    uint64_t bits = ATOMIC_LOAD_ACQ(&r->jb.tx_arrival);
    memcpy(&arrival, &bits, sizeof(arrival));
    telemetry_add(&r->telemetry,
                  (TelemetryRow){.nframes     = (int)b->frames,
                                 .avail       = b->level,
                                 .fifo        = r->drift_comp ? drift_src_avail(&r->src) : 0,
                                 .target      = (int)r->jb.target_frames,
                                 .started     = r->jb.playing,
                                 .drift       = r->drift_comp,
                                 .ratio       = r->drift.ratio,
                                 .tx_rate     = r->net.clock.est.rate,
                                 .tx_unc      = r->net.clock.est.slope_unc_ppm,
                                 .rx_rate     = r->clock.rate,
                                 .rx_unc      = r->clock.slope_unc_ppm,
                                 .underruns   = r->underruns,
                                 .src_starved = r->src_starved,
                                 .tx_burst    = (unsigned)b->tx_burst,
                                 .rx_burst    = (unsigned)b->rx_burst,
                                 .skipped     = r->jb.skipped,
                                 .written     = r->net.written,
                                 /* frames since the last packet */
                                 .since = bits ? (b->now - arrival) * (double)r->sample_rate : 0.0});
}
#endif

static void silence(int32_t *const *outputs, int channels, size_t from, size_t to) {
    for (int ch = 0; ch < channels; ch++) memset(outputs[ch] + from, 0, (to - from) * sizeof(int32_t));
}

/* Play through the sample rate converter.  Returns the frames produced. */
static size_t play_converted(Receiver *r, const JbBlock *b, int32_t *const *outputs, size_t fifo, size_t skip) {
    tx_clock_read(&r->net.clock, &r->tx_clock);
    DriftInput in = {.block  = *b,
                     .held   = fifo,
                     .read   = r->jb.rb.read_frames,
                     .tx     = r->tx_clock,
                     .rx     = rate_fix(&r->clock),
                     .played = r->played};
    drift_src_set_ratio(&r->src, drift_ctl_step(&r->drift, &in));

    /* Read only what the SRC needs to keep its filter history plus the
     * current output block fed.  This keeps the ring and FIFO levels
     * stable instead of indefinitely shifting frames from the ring into
     * the FIFO whenever the two clocks differ slightly. */
    size_t want   = drift_src_input_needed(&r->src, b->frames);
    size_t needed = want > fifo ? want - fifo : 0;
    if (needed > r->src_buf_frames) needed = r->src_buf_frames;
    if (needed > b->level) needed = b->level;
    if (needed > 0) {
        size_t read = jb_read(&r->jb, r->src_buf, needed, &skip);
        drift_src_push(&r->src, r->src_buf, read);
        if (skip > 0) drift_ctl_skipped(&r->drift, skip);
    }

    size_t produced = 0;
    drift_src_process(&r->src, outputs, b->frames, &produced);
    if (produced < b->frames) {
        r->src_starved++;
        drift_src_reset(&r->src);
        drift_ctl_pause(&r->drift);
    }
    return produced;
}

/* One output block of at most buffer_size frames. */
static void play_block(Receiver *r, int32_t *const *outputs, size_t frames) {
    double now = mono_seconds();

    /* Stream discontinuity signalled by the network thread. */
    if (jb_apply_reset(&r->jb) && r->drift_comp) {
        drift_src_reset(&r->src);
        drift_ctl_reset(&r->drift);
    }

    JbBlock b = jb_begin(&r->jb, frames, now);

    r->played += (uint64_t)frames;
    if (r->drift_comp) {
        double at = now;
#ifdef ULLLAS_TEST_BACKEND
        at = test_backend_rx_timestamp(at);
#endif
        rate_add(&r->clock, r->played, at, (double)r->sample_rate);
    }
#ifdef ULLLAS_TEST_BACKEND
    add_telemetry(r, &b);
#endif

    if (!r->jb.playing && !jb_prime(&r->jb, &b)) {
        silence(outputs, r->channels, 0, frames);
        return;
    }

    /* The converter's FIFO is part of the total buffered audio. */
    size_t fifo = r->drift_comp ? drift_src_avail(&r->src) : 0;
    size_t skip = jb_surplus(&r->jb, &b, b.level + fifo);
    size_t done = r->drift_comp ? play_converted(r, &b, outputs, fifo, skip)
                                : jb_read_planar(&r->jb, outputs, frames, &skip);
    if (done < frames) {
        /* The converter has filled up the block itself. */
        if (!r->drift_comp) silence(outputs, r->channels, done, frames);
        r->underruns++;
        /* Do not keep playing at a depleted level: wait until the configured
         * reserve is there again, exactly like at the start.  The user chose
         * its size; honor it consistently. */
        jb_stop(&r->jb);
    }
}

int receiver_callback(const int32_t *const *inputs, int32_t *const *outputs, int nframes, void *userdata) {
    Receiver *r = (Receiver *)userdata;
    (void)inputs;

    if (nframes <= r->buffer_size) {
        play_block(r, outputs, (size_t)nframes);
        return 0;
    }
    /* A device may ask for more than its nominal block (CoreAudio): the
     * staging buffers are sized for one block, so render it in pieces. */
    int32_t *part[MAX_CHANNELS];
    for (int off = 0; off < nframes; off += r->buffer_size) {
        int n = nframes - off < r->buffer_size ? nframes - off : r->buffer_size;
        for (int ch = 0; ch < r->channels; ch++) part[ch] = outputs[ch] + off;
        play_block(r, part, (size_t)n);
    }
    return 0;
}

/* ----------------------------------------------------------------------
 *  Setup
 * ---------------------------------------------------------------------- */

/* Audio to keep in reserve.  With FEC a lost packet is rebuilt when the parity
 * packet at the end of its group arrives, up to N-1 packets later; the buffer
 * has to bridge that wait on top of --jitter, up to the documented N+1. */
static size_t reserve_frames(const Config *cfg, int buffer_size) {
    unsigned packets = cfg->jitter_packets;
    unsigned group   = cfg->fec_group_size;
    if (group > 0 && packets <= group) packets = group - 1 + (packets < 2 ? packets : 2);
    size_t frames = (size_t)packets * (size_t)buffer_size;
    /* The SRC filter history is tiny (~0.3 ms) and lives inside the configured
     * jitter delay; it must not add another full packet of playback latency.
     * Only tiny buffer sizes need a floor so the resampler always has its TAPS
     * history available. */
    if (cfg->drift_comp && frames < DRIFT_SRC_TAPS + 2) frames = DRIFT_SRC_TAPS + 2;
    return frames;
}

int receiver_init(Receiver *r, const Config *cfg, int sample_rate, int buffer_size) {
    memset(r, 0, sizeof(*r));
    r->net.rx.sock = ULLLAS_INVALID_SOCKET; /* nothing to close yet, see receiver_destroy() */
    r->channels    = cfg->out_channel_count;
    r->sample_rate = sample_rate;
    r->buffer_size = buffer_size;
    r->drift_comp  = cfg->drift_comp ? 1 : 0;

    /* The SRC input staging buffer and internal FIFO must hold a full
     * receiver block even at the most extreme supported ratio. */
    double max_step   = 1.0 / (1.0 - DRIFT_MAX_RATIO_DEV);
    r->src_buf_frames = (size_t)ceil((double)buffer_size * max_step) + (size_t)DRIFT_SRC_TAPS + 64u;

    if (jb_init(&r->jb, r->channels, sample_rate, (size_t)buffer_size, reserve_frames(cfg, buffer_size),
                r->src_buf_frames, r->drift_comp) != 0) {
        fprintf(stderr, "Failed to allocate the jitter buffer\n");
        return -1;
    }
    if (rx_stream_init(&r->net, cfg, sample_rate, &r->jb) != 0) return -1;

    rate_reset(&r->clock);
    drift_ctl_init(&r->drift, sample_rate, buffer_size);
    if (r->drift_comp) {
        drift_src_init_capacity(&r->src, r->channels, r->src_buf_frames + 256u);
        r->src_buf = (int32_t *)calloc(r->src_buf_frames * (size_t)r->channels, sizeof(int32_t));
        if (!r->src_buf || !r->src.buf) {
            fprintf(stderr, "Failed to allocate drift SRC buffer\n");
            return -1;
        }
    }
    return 0;
}

void receiver_destroy(Receiver *r) {
    rx_stream_destroy(&r->net);
    drift_src_destroy(&r->src);
    free(r->src_buf);
    r->src_buf = NULL;
    jb_destroy(&r->jb);
}

/* ----------------------------------------------------------------------
 *  Running it
 * ---------------------------------------------------------------------- */

/* The counters so far; the level range starts over. */
static RxReport receiver_report(Receiver *r) {
    const RxStream *net = &r->net;
    RxReport        report = {.frames      = net->frames,
                              .packets     = net->packets,
                              .lost        = net->lost,
                              .recovered   = net->recovered,
                              .dups        = net->dups,
                              .reorders    = net->reorders,
                              .fec_data    = net->fec_data,
                              .fec_parity  = net->fec_parity,
                              .underruns   = r->underruns,
                              .src_starved = r->src_starved,
                              .ratio       = r->drift.ratio,
                              .level_min   = r->jb.level_min,
                              .level_max   = r->jb.level_max,
                              .peak        = net->peak};
    r->jb.level_min = (size_t)-1;
    r->jb.level_max = 0;
    return report;
}

int run_receiver(const Config *cfg) {
    Receiver r;
    Status   status;
    RxReport report;
    int      result = -1, ready = 0, playing = 0;
    memset(&r, 0, sizeof(r));

    AudioBackend *audio = audio_backend_create(cfg->backend, cfg->client_name);
    if (!audio) return -1;

    if (audio->vtable->init(audio, cfg->device_name, cfg->sample_rate, 0, cfg->out_channel_count, NULL,
                            cfg->out_channel_map, (int)cfg->buffer_size, receiver_callback, &r) != 0) {
        fprintf(stderr, "Failed to init audio\n");
        goto cleanup;
    }
    status_init(&status, cfg, cfg->out_channel_count, (int)audio->sample_rate, audio->buffer_size);
    status_receiver_advice(&status);

    ready = 1;
    if (receiver_init(&r, cfg, (int)audio->sample_rate, audio->buffer_size) != 0) goto cleanup;
#ifdef ULLLAS_TEST_BACKEND
    if (telemetry_open(&r.telemetry) != 0) goto cleanup;
#endif
    rt_lock_memory();

    if (audio->vtable->start(audio) != 0) {
        fprintf(stderr, "Failed to start audio\n");
        goto cleanup;
    }
    playing = 1;

    /* Open the socket only now that audio is running: whatever a live sender
     * delivers while the driver starts up would queue in the socket and come
     * out as extra latency. */
    if (rx_stream_start(&r.net, cfg) != 0) goto cleanup;
#ifdef ULLLAS_TEST_BACKEND
    test_mark_ready();
#endif

    status_receiver_ready(&status, (int)r.jb.target_frames);
    r.jb.level_min = (size_t)-1;
    while (app_should_run() && !ATOMIC_LOAD_INT(&audio->needs_restart) && !ATOMIC_LOAD_INT(&r.net.failed)) {
        main_sleep_ms(100);
#ifdef ULLLAS_TEST_BACKEND
        telemetry_write(&r.telemetry);
#endif
        status_foreign_stream(&status, ATOMIC_LOAD_INT(&r.net.fec_foreign), ATOMIC_LOAD_ACQ(&r.net.rx.foreign_format));
        if (!status_due(&status)) continue;
        report = receiver_report(&r);
        status_receiver(&status, &report);
    }

    rx_stream_stop(&r.net);
    result = ATOMIC_LOAD_INT(&audio->needs_restart) || ATOMIC_LOAD_INT(&r.net.failed) ? RUN_RESTART : 0;
    fprintf(stderr, "\nShutting down receiver...\n");
    report = receiver_report(&r);
    status_receiver_final(&status, &report);

cleanup:
    /* The device goes first: its callback uses everything else. */
    if (playing) audio->vtable->stop(audio);
#ifdef ULLLAS_TEST_BACKEND
    telemetry_close(&r.telemetry);
#endif
    audio->vtable->destroy(audio);
    free(audio);
    if (ready) receiver_destroy(&r);
    return result;
}
