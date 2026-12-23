#ifndef ULLLAS_RX_SEQ_H
#define ULLLAS_RX_SEQ_H

/* Receiver sequence gate: decides whether a packet continues the current
 * stream, is a duplicate/late packet, or starts a new stream.
 *
 * A packet that does not fit (sequence behind the stream, or further ahead
 * than the elapsed time can explain) is never trusted on its own: one stray
 * packet used to move the expected sequence and silence the real stream for
 * seconds.  Only two consecutive packets of the same foreign stream, seen
 * while the current stream has been quiet for RX_SEQ_TIMEOUT_S, are taken as
 * a restarted sender.  A second sender on the same port is ignored for as
 * long as the current stream is alive. */

#include <stdint.h>

#define RX_SEQ_TIMEOUT_S 0.1
/* Gaps shorter than this are always plausible (queued bursts with loss). */
#define RX_SEQ_SLACK_S   0.25

typedef enum {
    RX_SEQ_OK,      /* continues the stream; *missing packets were skipped */
    RX_SEQ_DUP,     /* same sequence as the last accepted packet */
    RX_SEQ_LATE,    /* behind the stream (reordered) */
    RX_SEQ_FOREIGN, /* implausibly far ahead, ignored */
    RX_SEQ_RESTART  /* new stream; this packet is its first */
} RxSeqResult;

typedef struct {
    int      have_last;
    uint32_t last;
    double   last_time; /* arrival of the last accepted packet, s */
    int      have_probe;
    uint32_t probe;     /* last packet that did not fit */
} RxSeq;

/* `packet_s` is the playing time of one packet, `now` a monotonic time. */
static inline RxSeqResult rx_seq_check(RxSeq *s, uint32_t seq, double packet_s, double now, uint32_t *missing) {
    *missing = 0;
    RxSeqResult result = RX_SEQ_OK;
    if (s->have_last) {
        int32_t diff    = (int32_t)(seq - s->last);
        double  elapsed = now - s->last_time;
        if (diff == 0) return RX_SEQ_DUP;
        /* FEC parity packets take sequence numbers but no playing time: at
         * most one per two data packets, hence the factor 1.5. */
        if (diff < 0 || (double)(diff - 1) * packet_s > 1.5 * elapsed + RX_SEQ_SLACK_S) {
            int confirmed = s->have_probe && seq == s->probe + 1u && elapsed >= RX_SEQ_TIMEOUT_S;
            s->have_probe = 1;
            s->probe      = seq;
            if (!confirmed) return diff < 0 ? RX_SEQ_LATE : RX_SEQ_FOREIGN;
            result = RX_SEQ_RESTART;
        } else {
            *missing = (uint32_t)diff - 1u;
        }
    }
    s->have_last  = 1;
    s->last       = seq;
    s->last_time  = now;
    s->have_probe = 0;
    return result;
}

#endif
