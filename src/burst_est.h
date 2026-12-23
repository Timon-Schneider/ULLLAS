#ifndef ULLLAS_BURST_EST_H
#define ULLLAS_BURST_EST_H

/* Estimates how many frames arrive (or are consumed) back-to-back.
 *
 * A sender with a larger audio buffer delivers its packets in bursts, and
 * software ASIO engines run several client callbacks at once.  Both make the
 * buffer level a sawtooth.  The lower quartile of the recent bursts is used so
 * that network hiccups, which merge some blocks, do not count as structure. */

#include <stdint.h>

#define BURST_HISTORY 8

typedef struct {
    double   last_t;
    uint32_t current;
    uint32_t history[BURST_HISTORY];
    int      count, pos;
} BurstEst;

/* Feed one packet/callback of `frames` at time `t`; returns the estimate. */
static inline uint32_t burst_add(BurstEst *b, uint32_t frames, double t, double sample_rate) {
    if (b->current > 0 && (t - b->last_t) * sample_rate > 0.25 * (double)frames) {
        b->history[b->pos] = b->current;
        b->pos             = (b->pos + 1) % BURST_HISTORY;
        if (b->count < BURST_HISTORY) b->count++;
        b->current = 0;
    }
    b->current += frames;
    b->last_t = t;
    if (b->count == 0) return b->current;

    /* Third smallest of eight; the smallest while the history fills. */
    uint32_t low[3] = {UINT32_MAX, UINT32_MAX, UINT32_MAX};
    for (int i = 0; i < b->count; i++) {
        uint32_t v = b->history[i];
        for (int k = 0; k < 3; k++) {
            if (v < low[k]) {
                uint32_t tmp = low[k];
                low[k]       = v;
                v            = tmp;
            }
        }
    }
    return b->count == BURST_HISTORY ? low[2] : low[0];
}

#endif
