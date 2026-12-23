#ifndef ULLLAS_TX_CLOCK_H
#define ULLLAS_TX_CLOCK_H

/* The sender's clock as seen from the receiver: how fast it runs, and where the
 * jitter buffer's write position is on average.
 *
 * The network thread measures and publishes, the audio callback reads. */

#include "rate_est.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Network thread. */
    RateEstimator est;
    double        last_arrival;
    double        lag;   /* mean of (jitter-free - actual) write position, frames */
    double        lag_s; /* time averaged so far */

    /* Seqlock: a ClockFix as bits of doubles. */
    uint64_t seq, pub[4];
} TxClock;

/* ---- network thread ---- */

/* Forget the clock (a new stream begins). */
void tx_clock_reset(TxClock *c);
/* A data packet that continues the stream arrived at time `now`; `end` is the
 * sender's frame counter after it.  `written` is the same counter for the last
 * audio written to the jitter buffer so far, or NULL if there is none. */
void tx_clock_packet(TxClock *c, uint64_t end, double now, double sample_rate, const uint64_t *written);
/* `offset` converts the sender's frame counter to positions in the jitter buffer. */
void tx_clock_publish(TxClock *c, int64_t offset);

/* ---- audio callback ---- */

/* Get the average write position of the jitter buffer.  Never waits: if the
 * network thread is just publishing, *fix keeps its previous value. */
void tx_clock_read(const TxClock *c, ClockFix *fix);

#ifdef __cplusplus
}
#endif

#endif
