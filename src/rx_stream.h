#ifndef ULLLAS_RX_STREAM_H
#define ULLLAS_RX_STREAM_H

/* The network side of the receiver: takes packets from the socket, sorts out
 * losses, reordering, restarts and foreign streams, and writes the audio to the
 * jitter buffer.  Everything here runs on its own thread; other threads only read
 * the counters (stale values are fine). */

#include "config.h"
#include "fec.h"
#include "jitter_buf.h"
#include "network.h"
#include "plc.h"
#include "rt_thread.h"
#include "rx_seq.h"
#include "tx_clock.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    JitterBuf *jb;
    int        channels, sample_rate, bit_depth;
    int        fec_group;   /* our --fec, 0 = off */
    int        track_clock; /* drift compensation needs the sender's clock */
    int        track_peak;

    UdpReceiver rx;
    RtThread    thread;
    int         running, stop;
    int         failed; /* the socket is beyond repair */

    RxSeq            seq;
    PlcState         plc;
    FecRxState       fec;
    int              fec_active;   /* current stream uses our FEC layout */
    int              fec_foreign;  /* sender's differing FEC setting + 1 */
    const PcmHeader *fec_input;    /* packet being fed to the FEC window */
    uint64_t         written;      /* sender frame counter at the end of the last payload written */
    int              have_written;
    uint32_t         parity_gap;   /* packets found missing by a parity packet we do not use */
    TxClock          clock;

    int32_t *unpacked; /* one packet, interleaved */
    size_t   unpacked_frames;

    uint64_t frames, packets, lost, recovered, dups, reorders;
    uint64_t fec_data, fec_parity;
    int32_t  peak;
} RxStream;

/* Without the socket: rx_stream_packet() works from here on. */
int  rx_stream_init(RxStream *s, const Config *cfg, int sample_rate, JitterBuf *jb);
void rx_stream_destroy(RxStream *s);

/* Open the socket and start the thread. */
int rx_stream_start(RxStream *s, const Config *cfg);
/* Stop the thread and write out what still waits for FEC recovery. */
void rx_stream_stop(RxStream *s);

/* Handle one validated packet of our stream format, received at time `now`. */
void rx_stream_packet(RxStream *s, const PcmHeader *hdr, const uint8_t *payload, size_t payload_len, double now);

#ifdef __cplusplus
}
#endif

#endif
