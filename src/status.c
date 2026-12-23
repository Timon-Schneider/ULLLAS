#include "status.h"

#include <stdio.h>
#include <string.h>

#ifdef ULLLAS_TEST_BACKEND
#include "test_report.h"
#endif

typedef unsigned long long ull;

void status_init(Status *s, const Config *cfg, int channels, int sample_rate, int buffer_size) {
    memset(s, 0, sizeof(*s));
    s->cfg         = cfg;
    s->channels    = channels;
    s->sample_rate = sample_rate;
    s->buffer_size = buffer_size;
    if ((unsigned int)buffer_size != cfg->buffer_size) {
        fprintf(stderr, "Warning: requested buffer size %u, driver uses %d\n", cfg->buffer_size, buffer_size);
    }
    if ((unsigned int)sample_rate != cfg->sample_rate) {
        fprintf(stderr, "Warning: requested sample rate %u, driver uses %d\n", cfg->sample_rate, sample_rate);
    }
}

int status_due(Status *s) {
    time_t now = time(NULL);
    if (now - s->last < STATUS_INTERVAL_S) return 0;
    s->last = now;
    return 1;
}

/* ----------------------------------------------------------------------
 *  Sender
 * ---------------------------------------------------------------------- */

void status_sender_ready(Status *s) {
    const Config *cfg = s->cfg;
    fprintf(stderr, "ULLLAS sender: %d ch @ %u Hz, %u-bit, buffer %u -> %s%s\n", s->channels, (unsigned)s->sample_rate,
            cfg->bit_depth, (unsigned)s->buffer_size, cfg->target_addr, cfg->fec_group_size > 0 ? " [FEC]" : "");
#ifdef _WIN32
    fprintf(stderr, "Configure ASIO4ALL tray icon to enable your input device.\n");
#endif
    s->start = s->last = time(NULL);
}

void status_sender(Status *s, const TxReport *r) {
    if (s->cfg->verbose) {
        fprintf(stderr, "\rTX: %llu frames, %llu sends with errors, FEC parity %llu, peak %d          \n",
                (ull)r->frames, (ull)r->errors, (ull)r->parity, (int)r->peak);
    } else {
        fprintf(stderr, "\rTX: %llu frames, %llu sends with errors, FEC parity %llu          \n", (ull)r->frames,
                (ull)r->errors, (ull)r->parity);
    }
#ifdef ULLLAS_TEST_BACKEND
    test_report_sender(s, r, 0);
#endif
}

void status_sender_final(const Status *s, const TxReport *r) {
#ifdef ULLLAS_TEST_BACKEND
    test_report_sender(s, r, 1);
#else
    (void)s;
    (void)r;
#endif
}

/* ----------------------------------------------------------------------
 *  Receiver
 * ---------------------------------------------------------------------- */

void status_receiver_advice(const Status *s) {
    if (s->cfg->jitter_packets < 2) {
        fprintf(stderr,
                "Warning: --jitter %u is too low for unsynced clocks. "
                "Use --jitter 2 or higher.\n",
                s->cfg->jitter_packets);
    }
    if (!s->cfg->drift_comp) {
        fprintf(stderr,
                "Note: --drift-comp is off. If sender and receiver use independent "
                "clocks, audio may drift and glitch over time. Consider adding "
                "--drift-comp as a safeguard.\n");
    }
}

void status_receiver_ready(Status *s, int target_frames) {
    const Config *cfg = s->cfg;
    fprintf(stderr,
            "ULLLAS receiver: %d ch @ %u Hz, %u-bit, buffer %u, jitter %u pkts (%d frames)%s%s%s -> port %u\n",
            s->channels, (unsigned)s->sample_rate, cfg->bit_depth, (unsigned)s->buffer_size, cfg->jitter_packets,
            target_frames, cfg->plc ? " [PLC]" : "", cfg->fec_group_size > 0 ? " [FEC]" : "",
            cfg->drift_comp ? " [drift-comp]" : "", cfg->port);
    if (cfg->drift_comp) {
        fprintf(stderr, "Drift target: %d frames\n", target_frames);
    }
#ifdef _WIN32
    fprintf(stderr, "IMPORTANT: Click the ASIO4ALL tray icon and enable your speaker/headphone output!\n");
#endif
    fprintf(stderr, "Waiting for stream (need %d frames to start)...\n", target_frames + s->buffer_size);
    s->start = s->last = time(NULL);
}

void status_receiver(Status *s, const RxReport *r) {
    /* No callback since the last report leaves the minimum unset. */
    size_t lo = r->level_min == (size_t)-1 ? 0 : r->level_min;
    size_t hi = r->level_max;
    if (s->level < 1.0) s->level = (double)(lo + hi) * 0.5;
    else s->level = s->level * 0.7 + (double)(lo + hi) * 0.15;
    unsigned level = (unsigned)(s->level + 0.5);

    if (s->cfg->verbose) {
        fprintf(stderr,
                "\rRX: %llu pkts, lost %llu, recovered %llu, dups %llu, reord %llu, drift-ratio %.6f, "
                "underrun %d, srcstarve %llu, buf %u (%u-%u) frames, peak %d          \n",
                (ull)r->packets, (ull)r->lost, (ull)r->recovered, (ull)r->dups, (ull)r->reorders, r->ratio,
                r->underruns, (ull)r->src_starved, level, (unsigned)lo, (unsigned)hi, (int)r->peak);
    } else {
        fprintf(stderr,
                "\rRX: %llu pkts, lost %llu, recovered %llu, underrun %d, srcstarve %llu, buf %u (%u-%u) "
                "frames          \n",
                (ull)r->packets, (ull)r->lost, (ull)r->recovered, r->underruns, (ull)r->src_starved, level,
                (unsigned)lo, (unsigned)hi);
    }
#ifdef ULLLAS_TEST_BACKEND
    test_report_receiver(s, r, 0);
#endif
}

void status_foreign_stream(Status *s, int fec, uint64_t format) {
    if (fec && fec != s->fec_noted) {
        fprintf(stderr, "Note: sender uses --fec %d but this receiver --fec %u; playing without loss recovery.\n",
                fec - 1, s->cfg->fec_group_size);
    }
    s->fec_noted = fec;

    if (format != s->format_noted) {
        fprintf(stderr,
                "Note: ignoring a stream with %u ch @ %u Hz, %u-bit; this receiver is set to %d ch @ %d Hz, "
                "%u-bit. Both ends must match.\n",
                (unsigned)(format >> 8 & 0xFF), (unsigned)(format >> 16), (unsigned)(format & 0xFF), s->channels,
                s->sample_rate, s->cfg->bit_depth);
    }
    s->format_noted = format;
}

void status_receiver_final(const Status *s, const RxReport *r) {
#ifdef ULLLAS_TEST_BACKEND
    test_report_receiver(s, r, 1);
#else
    (void)s;
    (void)r;
#endif
}
