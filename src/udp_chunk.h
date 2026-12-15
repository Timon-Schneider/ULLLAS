#ifndef ULLLAS_UDP_CHUNK_H
#define ULLLAS_UDP_CHUNK_H

/* Balanced MTU chunk planner for the sender.
 *
 * A block of `samples` frames is split into the minimum number of packets
 * that fit `max_per_pkt` frames each, with all chunks within one frame of
 * each other.  This avoids a tiny trailing datagram (e.g. 240+16 frames for
 * a 256-frame 24-bit stereo block), whose loss would make the receiver's
 * concealment length wrong and permanently grow the jitter buffer.
 */

static inline int udp_chunk_packet_count(int samples, int max_per_pkt) {
    if (samples <= 0 || max_per_pkt <= 0) return 0;
    return (samples + max_per_pkt - 1) / max_per_pkt;
}

static inline int udp_chunk_size(int remaining, int packets_left, int max_per_pkt) {
    if (remaining <= 0 || packets_left <= 0 || max_per_pkt <= 0) return 0;
    int chunk = (remaining + packets_left - 1) / packets_left;
    if (chunk > max_per_pkt) chunk = max_per_pkt;
    if (chunk < 1) chunk = 1;
    return chunk;
}

#endif
