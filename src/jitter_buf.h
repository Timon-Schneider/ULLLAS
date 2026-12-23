#ifndef ULLLAS_JITTER_BUF_H
#define ULLLAS_JITTER_BUF_H

/* The jitter buffer: keeps as much audio in reserve as configured, and never
 * more than that.
 *
 * The network thread writes, the audio callback reads.  Levels are in frames.
 * The level moves in steps (packets arriving, blocks being played), so "the"
 * level always means its average right before a callback takes its block; this
 * unit works out where that average should be, when playback may start, and how
 * much to skip if too much audio has piled up. */

#include "burst_est.h"
#include "ringbuffer.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    RingBuffer rb;
    int        channels, sample_rate;
    size_t     block_frames;  /* nominal size of a callback */
    size_t     target_frames; /* reserve left after a callback has taken its block */
    int        compensated;   /* drift compensation takes care of a small surplus */

    /* Written by the network thread. */
    BurstEst tx_burst;
    int      tx_burst_frames; /* published to the audio callback */
    uint64_t tx_arrival;      /* time of the last data packet (bits of a double), likewise */

    /* Written by the audio callback. */
    int      playing; /* not priming; read by the network thread */
    BurstEst rx_burst;
    double   trim_sum; /* of the level at each callback in the window */
    uint64_t trim_count;
    int32_t *fade_buf; /* 2 * max_read interleaved frames */
    size_t   max_read;
    uint64_t skipped; /* surplus frames dropped so far */
    size_t   level_min, level_max;
} JitterBuf;

/* What one audio callback finds. */
typedef struct {
    double now;
    size_t frames;     /* size of its block */
    size_t level;      /* frames in the ring buffer */
    size_t want;       /* average level to hold */
    size_t tx_burst;   /* frames that arrive at once */
    size_t rx_burst;   /* frames taken at once */
    size_t rx_extra;   /* ... by callbacks other than this one */
    size_t sawtooth;   /* how far bursts beyond one block move the level */
    size_t skip_limit; /* a surplus from this size on is skipped */
} JbBlock;

/* max_read: most frames ever read at once.  Returns 0 on success. */
int  jb_init(JitterBuf *jb, int channels, int sample_rate, size_t block_frames, size_t target_frames, size_t max_read,
             int compensated);
void jb_destroy(JitterBuf *jb);

/* ---- network thread ---- */

/* A data packet that continues the stream has arrived. */
void jb_arrival(JitterBuf *jb, uint32_t frames, double now);
int  jb_playing(JitterBuf *jb);
/* How much of a gap in the stream to fill in. */
size_t jb_gap_room(const JitterBuf *jb, int playing);
void   jb_write(JitterBuf *jb, const int32_t *interleaved, size_t frames);
/* A new stream begins: drop everything written so far. */
void jb_request_reset(JitterBuf *jb);

/* ---- audio callback ---- */

/* Returns 1 if a new stream has begun. */
int     jb_apply_reset(JitterBuf *jb);
JbBlock jb_begin(JitterBuf *jb, size_t frames, double now);
/* While not playing: start if there is enough audio by now.  Drops what is too
 * much right away, adjusting b->level.  Returns 0 as long as there is not. */
int jb_prime(JitterBuf *jb, JbBlock *b);
/* Returns how many frames to skip because the average level (the ring buffer
 * plus what the caller holds) is too high. */
size_t jb_surplus(JitterBuf *jb, const JbBlock *b, size_t level);
/* Read up to n <= max_read frames; with *skip > 0, cross-fade from the current
 * position to the audio *skip frames later.  *skip is cleared if there is not
 * enough audio for that.  Returns the frames read. */
size_t jb_read(JitterBuf *jb, int32_t *interleaved, size_t n, size_t *skip);
size_t jb_read_planar(JitterBuf *jb, int32_t *const *planar, size_t n, size_t *skip);
/* Ran dry: wait until the configured reserve is there again. */
void jb_stop(JitterBuf *jb);

#ifdef __cplusplus
}
#endif

#endif
