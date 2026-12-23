#include "tx_clock.h"
#include "atomics.h"
#include "rx_seq.h"

#include <string.h>

/* Averaging time of the write position's lag. */
#define TX_LAG_TAU_S 2.0

void tx_clock_reset(TxClock *c) {
    rate_reset(&c->est);
    c->lag   = 0.0;
    c->lag_s = 0.0;
}

/* Average how far the buffer's write position trails the fitted sender clock.
 * It stands still between arrivals, so over one interval the mean distance is
 * the one at its midpoint.  This covers everything that lowers the average
 * level: sender block size, network jitter, waiting for FEC recovery. */
static void track_lag(TxClock *c, double now, double sample_rate, uint64_t written) {
    double dt = now - c->last_arrival;
    if (!c->est.valid || dt <= 0.0 || dt >= RX_SEQ_TIMEOUT_S) return;
    double ideal = rate_position(&c->est, now - 0.5 * dt, sample_rate);
    if (c->lag_s < TX_LAG_TAU_S) c->lag_s += dt;
    c->lag += dt / c->lag_s * (ideal - (double)written - c->lag);
}

void tx_clock_packet(TxClock *c, uint64_t end, double now, double sample_rate, const uint64_t *written) {
    /* End of packet: the last (least delayed) packet of a block then marks the
     * end of that block, however it was split. */
    rate_add(&c->est, end, now, sample_rate);
    if (written) track_lag(c, now, sample_rate, *written);
    c->last_arrival = now;
}

void tx_clock_publish(TxClock *c, int64_t offset) {
    ClockFix fix = rate_fix(&c->est);
    fix.pos      = fix.pos - c->lag + (double)offset;

    const double v[4]  = {fix.rate, fix.unc_ppm, fix.t, fix.pos};
    uint64_t     count = c->seq;
    ATOMIC_STORE_REL(&c->seq, count + 1u);
    ATOMIC_FENCE();
    for (int i = 0; i < 4; i++) {
        uint64_t u;
        memcpy(&u, &v[i], sizeof(u));
        ATOMIC_STORE_REL(&c->pub[i], u);
    }
    ATOMIC_STORE_REL(&c->seq, count + 2u);
}

void tx_clock_read(const TxClock *c, ClockFix *fix) {
    uint64_t count = ATOMIC_LOAD_ACQ(&c->seq);
    double   v[4];
    if (count & 1u) return;
    for (int i = 0; i < 4; i++) {
        uint64_t u = ATOMIC_LOAD_ACQ(&c->pub[i]);
        memcpy(&v[i], &u, sizeof(u));
    }
    ATOMIC_FENCE();
    if (ATOMIC_LOAD_ACQ(&c->seq) == count) *fix = (ClockFix){v[0], v[1], v[2], v[3]};
}
