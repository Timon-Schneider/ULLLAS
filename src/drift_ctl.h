#ifndef ULLLAS_DRIFT_CTL_H
#define ULLLAS_DRIFT_CTL_H

/* Drift control: decides for every block how fast to play, so that playback
 * follows the sender's clock and the buffer level stays where it should be.
 *
 * This is pure arithmetic on the numbers handed in - no clock, no threads, no
 * audio - and can be run against a simulated buffer (see tests/unit_tests.c). */

#include "jitter_buf.h"
#include "rate_est.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The ratio never leaves 1 +/- this. */
#define DRIFT_MAX_RATIO_DEV 0.02

/* What is known when a block is about to be played. */
typedef struct {
    JbBlock  block;  /* its size, the buffer level it finds and the one it should find */
    size_t   held;   /* audio taken from the jitter buffer that waits in the converter */
    uint64_t read;   /* read position of the jitter buffer */
    ClockFix tx;     /* its average write position, by the sender's clock */
    ClockFix rx;     /* frames played, by the clock of our device */
    uint64_t played; /* frames played as counted, including this block */
} DriftInput;

typedef struct {
    double sample_rate, block; /* nominal block size */
    double ratio;              /* the result: output frames per input frame */

    double level;       /* buffered audio, averaged */
    double level_seen;  /* ... as it went into the average last */
    int    level_known;
    double feed;        /* ratio of the two clocks, averaged */
    int    feed_known;
    double centre;      /* slow correction of a small, lasting offset */
} DriftCtl;

void drift_ctl_init(DriftCtl *c, int sample_rate, int block_frames);
/* A new stream begins: start from scratch. */
void drift_ctl_reset(DriftCtl *c);
/* Playback pauses until the buffer is full again.  The level starts over, but
 * the clocks have not changed. */
void drift_ctl_pause(DriftCtl *c);

/* Returns the ratio to play this block with. */
double drift_ctl_step(DriftCtl *c, const DriftInput *in);
/* The jitter buffer has skipped that many frames since the last step. */
void drift_ctl_skipped(DriftCtl *c, size_t frames);

#ifdef __cplusplus
}
#endif

#endif
