#include "rx_stream.h"

#include "atomics.h"
#include "pcm_proto.h"
#include "peak.h"
#include "platform.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* With no stream for this long, renew the multicast membership: the join may
 * have failed (network not up yet) or have been forgotten by the switch. */
#define RX_REJOIN_INTERVAL_S 3.0
/* Consecutive socket errors (10 ms apart) before the receiver is rebuilt. */
#define RX_MAX_SOCKET_ERRORS 100

/* ----------------------------------------------------------------------
 *  Writing audio
 * ---------------------------------------------------------------------- */

static void publish_clock(RxStream *s) {
    if (s->track_clock) tx_clock_publish(&s->clock, (int64_t)(s->jb->rb.write_frames - s->written));
}

/* The stream restarts from scratch: discard what is buffered and forget the
 * sender's clock. */
static void restart_stream(RxStream *s) {
    s->have_written = 0;
    s->written      = 0;
    s->parity_gap   = 0;
    plc_reset(&s->plc);
    tx_clock_reset(&s->clock);
    tx_clock_publish(&s->clock, (int64_t)s->jb->rb.write_frames);
    jb_request_reset(s->jb);
}

/* Fill in for lost audio so the timeline stays intact, as far as jb_gap_room()
 * allows. */
static void conceal(RxStream *s, uint64_t frames) {
    if (frames == 0) return; /* only parity is missing, no audio */
    int playing = jb_playing(s->jb);
    /* While the output is silent, continuing the old audio would pop. */
    if (!playing) plc_mute(&s->plc);
    size_t room = jb_gap_room(s->jb, playing);
    if (frames > room) frames = room;

    /* Also without any room: the audio after the gap has to be blended in. */
    do {
        size_t chunk = frames < s->unpacked_frames ? (size_t)frames : s->unpacked_frames;
        plc_conceal(&s->plc, chunk, s->unpacked);
        jb_write(s->jb, s->unpacked, chunk);
        s->frames += (uint64_t)chunk;
        frames -= (uint64_t)chunk;
    } while (frames > 0);
}

/* Determine how many frames a sequence gap actually represents.  The
 * sender's frame timestamp gives the exact count even when MTU chunking
 * produces packets of slightly different sizes (e.g. 241 -> 121+120);
 * using the next packet's num_samples would otherwise shift the timeline
 * by one frame per lost packet.  A difference of zero means that only FEC
 * parity packets were skipped.  Falls back to packet-count * nominal size
 * for malformed/hostile timestamp jumps. */
static uint64_t gap_frames(const RxStream *s, uint32_t missing_packets, uint16_t packet_frames, uint64_t timestamp) {
    uint64_t fallback = (uint64_t)missing_packets * (uint64_t)packet_frames;
    if (s->have_written && timestamp >= s->written) {
        uint64_t diff = timestamp - s->written;
        if (diff <= fallback * 2u + 64u) return diff;
    }
    return fallback;
}

static size_t payload_bytes(const RxStream *s, int num_samples) {
    return (size_t)num_samples * (size_t)s->channels * (size_t)pcm_bytes_per_sample(s->bit_depth);
}

/* Unpack one data payload and append it to the jitter buffer. */
static void deliver(RxStream *s, uint16_t num_samples, const uint8_t *payload, size_t payload_len) {
    if (num_samples > s->unpacked_frames) num_samples = (uint16_t)s->unpacked_frames;
    size_t want_bytes = payload_bytes(s, num_samples);
    if (want_bytes > payload_len) want_bytes = payload_len;
    size_t n = pcm_unpack_interleaved(payload, want_bytes, s->channels, s->bit_depth, s->unpacked,
                                      (int)s->unpacked_frames);
    if (n == 0) return;
    plc_observe_packet(&s->plc, s->unpacked, (int)n);

    jb_write(s->jb, s->unpacked, n);
    s->frames += (uint64_t)n;
    s->packets++;

    if (s->track_peak) {
        int32_t p = peak_of(s->unpacked, n * (size_t)s->channels);
        if (p > s->peak) s->peak = p;
    }
}

/* Called by the FEC window, in sequence order, for each data packet: received,
 * recovered, or unrecoverably lost (payload == NULL). */
static void emit_packet(uint32_t seq, uint16_t num_samples, const uint8_t *payload, int recovered, void *userdata) {
    RxStream *s = (RxStream *)userdata;

    /* Keep the sender timeline: exact for the packet that just arrived,
     * counted on for those released or given up along with it. */
    if (s->fec_input && seq == s->fec_input->seq) {
        s->written      = s->fec_input->timestamp + num_samples;
        s->have_written = 1;
    } else {
        s->written += num_samples;
    }

    if (payload == NULL) {
        s->lost++;
        s->packets++;
        conceal(s, num_samples);
        return;
    }
    if (recovered) s->recovered++;
    /* A slot never holds more than payload_size bytes, whatever the header of
     * that packet claimed. */
    deliver(s, num_samples, payload, s->fec.payload_size);
}

/* ----------------------------------------------------------------------
 *  Handling packets
 * ---------------------------------------------------------------------- */

void rx_stream_packet(RxStream *s, const PcmHeader *hdr, const uint8_t *payload, size_t payload_len, double now) {
    int      parity = (hdr->flags & PCM_FLAG_PARITY) != 0;
    uint32_t missing;
    double   packet_s = (double)hdr->num_samples / (double)s->sample_rate;

    RxSeqResult seq = rx_seq_check(&s->seq, hdr->seq, packet_s, now, &missing);
    if (seq == RX_SEQ_DUP) {
        s->dups++;
        return;
    }
    if (seq == RX_SEQ_FOREIGN) return;
    if (seq == RX_SEQ_LATE) s->reorders++;

    /* FEC only works if both ends use the same group size; a stream with
     * another layout is played without recovery instead of being "repaired"
     * with unrelated parity data. */
    int theirs  = (int)hdr->fec_group_size;
    int use_fec = s->fec_group > 0 && theirs == s->fec_group;
    if (seq == RX_SEQ_RESTART || use_fec != s->fec_active) {
        if (seq == RX_SEQ_LATE) return;
        if (s->fec_group > 0) fec_rx_reset(&s->fec);
        restart_stream(s);
        s->fec_active = use_fec;
    }
    ATOMIC_STORE_INT(&s->fec_foreign, theirs != s->fec_group ? theirs + 1 : 0);

    if (seq != RX_SEQ_LATE && !parity) {
        jb_arrival(s->jb, hdr->num_samples, now);
        if (s->track_clock) {
            tx_clock_packet(&s->clock, hdr->timestamp + hdr->num_samples, now, (double)s->sample_rate,
                            s->have_written ? &s->written : NULL);
        }
    }

    if (use_fec) {
        if (parity) s->fec_parity++;
        else s->fec_data++;
        if (payload_len != s->fec.payload_size) {
            /* New packet size: finish the old window, then resize. */
            fec_rx_flush(&s->fec, emit_packet, s);
            if (fec_rx_set_payload_size(&s->fec, payload_len) != 0) return;
        }
        s->fec_input = hdr;
        fec_rx_process(&s->fec, hdr->seq, parity, hdr->num_samples, payload, payload_len, emit_packet, s);
        s->fec_input = NULL;
        publish_clock(s);
        return;
    }

    /* Without FEC, gaps are concealed immediately and late packets are
     * dropped.  There is deliberately no reorder hold buffer because any
     * wait for a missing packet adds latency to the live audio path. */
    if (seq == RX_SEQ_LATE) return;
    /* Parity we cannot use still reveals that packets before it were lost;
     * the next data packet tells how much audio that was. */
    missing += s->parity_gap;
    s->parity_gap = parity ? missing : 0;
    if (parity) return;
    if (missing > 0) {
        uint64_t frames = gap_frames(s, missing, hdr->num_samples, hdr->timestamp);
        uint64_t lost   = (frames + hdr->num_samples - 1u) / hdr->num_samples;
        s->lost += lost;
        s->packets += lost;
        conceal(s, frames);
    }
    deliver(s, hdr->num_samples, payload, payload_len);
    s->written      = hdr->timestamp + hdr->num_samples;
    s->have_written = 1;
    publish_clock(s);
}

/* The receive loop runs on its own thread: the main thread prints the status
 * line, and a console write can block for as long as the user selects text or
 * scrolls. */
static void network_thread(void *arg) {
    RxStream *s = (RxStream *)arg;
    rt_raise_thread_priority();

    double last_packet = mono_seconds();
    int    errors      = 0;
    while (!ATOMIC_LOAD_INT(&s->stop)) {
        PcmHeader      hdr;
        const uint8_t *payload     = NULL;
        size_t         payload_len = 0;
        int            r           = udp_receiver_recv(&s->rx, &hdr, &payload, &payload_len);
        double         now         = mono_seconds();
        if (r > 0) {
            rx_stream_packet(s, &hdr, payload, payload_len, now);
            last_packet = now;
        } else if (now - last_packet >= RX_REJOIN_INTERVAL_S) {
            udp_receiver_rejoin(&s->rx);
            last_packet = now;
        }
        if (r >= 0) {
            errors = 0;
        } else if (++errors >= RX_MAX_SOCKET_ERRORS) {
            /* Not a hiccup (interface reset, resume from sleep). */
            ATOMIC_STORE_INT(&s->failed, 1);
            break;
        } else {
            sleep_ms(10);
        }
    }
}

/* ----------------------------------------------------------------------
 *  Setup
 * ---------------------------------------------------------------------- */

int rx_stream_init(RxStream *s, const Config *cfg, int sample_rate, JitterBuf *jb) {
    memset(s, 0, sizeof(*s));
    s->rx.sock     = ULLLAS_INVALID_SOCKET;
    s->jb          = jb;
    s->channels    = cfg->out_channel_count;
    s->sample_rate = sample_rate;
    s->bit_depth   = (int)cfg->bit_depth;
    s->fec_group   = (int)cfg->fec_group_size;
    s->track_clock = cfg->drift_comp ? 1 : 0;
    s->track_peak  = cfg->verbose ? 1 : 0;

    int max_packet = udp_compute_max_samples_per_packet(s->channels, s->bit_depth);
    if (max_packet <= 0) {
        fprintf(stderr, "Bad channels/bit_depth combination\n");
        return -1;
    }
    s->unpacked_frames = (size_t)max_packet;
    if (s->unpacked_frames < jb->block_frames) s->unpacked_frames = jb->block_frames;
    s->unpacked = (int32_t *)calloc(s->unpacked_frames * (size_t)s->channels, sizeof(int32_t));
    if (!s->unpacked) {
        fprintf(stderr, "Failed to allocate the packet buffer\n");
        return -1;
    }

    plc_init(&s->plc, s->channels, (unsigned)sample_rate, cfg->plc ? 1 : 0);
    tx_clock_reset(&s->clock);
    tx_clock_publish(&s->clock, 0);

    /* Slots are sized for any packet; the actual payload size follows the
     * sender, whose audio buffer need not match ours. */
    if (s->fec_group > 0 && fec_rx_init(&s->fec, s->fec_group, payload_bytes(s, max_packet)) != 0) {
        fprintf(stderr, "Failed to init FEC receiver\n");
        return -1;
    }
    return 0;
}

void rx_stream_destroy(RxStream *s) {
    udp_receiver_destroy(&s->rx);
    fec_rx_destroy(&s->fec);
    free(s->unpacked);
    s->unpacked = NULL;
}

int rx_stream_start(RxStream *s, const Config *cfg) {
    const char *mcast = (cfg->use_multicast && cfg->target_addr[0] != '\0') ? cfg->target_addr : NULL;
    if (udp_receiver_init(&s->rx, cfg->bind_addr, cfg->port, mcast, cfg->iface_addr, cfg->use_multicast,
                          s->sample_rate, s->channels, s->bit_depth,
                          udp_compute_max_samples_per_packet(s->channels, s->bit_depth)) != 0) {
        fprintf(stderr, "Failed to init network receiver\n");
        return -1;
    }
    if (rt_thread_start(&s->thread, network_thread, s) != 0) {
        fprintf(stderr, "Failed to start network thread\n");
        return -1;
    }
    s->running = 1;
    return 0;
}

void rx_stream_stop(RxStream *s) {
    if (!s->running) return;
    ATOMIC_STORE_INT(&s->stop, 1);
    rt_thread_join(&s->thread);
    s->running = 0;
    if (s->fec_group > 0) fec_rx_flush(&s->fec, emit_packet, s);
}
