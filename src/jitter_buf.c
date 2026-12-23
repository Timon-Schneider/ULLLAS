#include "jitter_buf.h"
#include "atomics.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Must stay larger than the maximum jitter target (8 packets * 4096
 * frames = 32768) plus a burst of arrivals; otherwise a large-buffer/small-
 * jitter configuration pins the ring full and silently drops incoming
 * packets. 65536 frames is ~1.36 s at 48 kHz. */
#define JB_CAPACITY_FRAMES 65536

/* Latency trim: outages, bursts and drifting clocks can leave more audio
 * buffered than configured.  If the average level over this window is too
 * high, the surplus is skipped.  There is deliberately no exception for links
 * that could use the extra cushion: how much to buffer is decided by --jitter,
 * not by the program. */
#define TRIM_WINDOW_S 1.0
/* Twice the surplus that is skipped anyway (our device dropped out for a moment)
 * is clear a little sooner.  Not at once: it often bridges the next dropout. */
#define TRIM_BACKLOG_S 0.7

int jb_init(JitterBuf *jb, int channels, int sample_rate, size_t block_frames, size_t target_frames, size_t max_read,
            int compensated) {
    memset(jb, 0, sizeof(*jb));
    jb->channels      = channels;
    jb->sample_rate   = sample_rate;
    jb->block_frames  = block_frames;
    jb->target_frames = target_frames;
    jb->max_read      = max_read;
    jb->compensated   = compensated;
    if (rb_init(&jb->rb, JB_CAPACITY_FRAMES, channels) != 0) return -1;
    jb->fade_buf = (int32_t *)calloc(2u * max_read * (size_t)channels, sizeof(int32_t));
    return jb->fade_buf ? 0 : -1;
}

void jb_destroy(JitterBuf *jb) {
    rb_destroy(&jb->rb);
    free(jb->fade_buf);
    jb->fade_buf = NULL;
}

/* ----------------------------------------------------------------------
 *  Network thread
 * ---------------------------------------------------------------------- */

void jb_arrival(JitterBuf *jb, uint32_t frames, double now) {
    uint32_t burst = burst_add(&jb->tx_burst, frames, now, (double)jb->sample_rate);
    uint64_t arrival;
    memcpy(&arrival, &now, sizeof(arrival));
    ATOMIC_STORE_REL(&jb->tx_arrival, arrival);
    ATOMIC_STORE_INT(&jb->tx_burst_frames, (int)burst);
}

int jb_playing(JitterBuf *jb) {
    return ATOMIC_LOAD_INT(&jb->playing);
}

/* The buffer is never filled beyond its normal level.  After an outage playback
 * has run dry and the missing time has already been played as silence; inserting
 * all of it again would delay everything that follows by the length of the
 * outage, permanently.  Filling up to the level at which playback starts, less
 * the block that is just arriving, is useful though: audio then resumes at once
 * and with exactly the configured cushion. */
size_t jb_gap_room(const JitterBuf *jb, int playing) {
    size_t block = jb->block_frames;
    size_t limit = jb->target_frames + block;
    size_t burst = (size_t)jb->tx_burst_frames;
    if (playing) {
        /* Leave room for packets that arrived early or in bursts. */
        limit += 2u * (burst > block ? burst : block);
    } else {
        limit = limit > burst ? limit - burst : jb->target_frames / 2; /* see jb_prime() */
    }
    size_t level = jb->rb.frame_count - rb_available_write_frames(&jb->rb);
    return level < limit ? limit - level : 0;
}

void jb_write(JitterBuf *jb, const int32_t *interleaved, size_t frames) {
    rb_write_interleaved(&jb->rb, interleaved, frames);
}

void jb_request_reset(JitterBuf *jb) {
    memset(&jb->tx_burst, 0, sizeof(jb->tx_burst));
    rb_request_reset(&jb->rb);
}

/* ----------------------------------------------------------------------
 *  Audio callback
 * ---------------------------------------------------------------------- */

static void reset_trim(JitterBuf *jb) {
    jb->trim_sum   = 0.0;
    jb->trim_count = 0;
}

static size_t common_divisor(size_t a, size_t b) {
    while (b > 0) {
        size_t rest = a % b;
        a           = b;
        b           = rest;
    }
    return a;
}

/* Peak-to-peak movement of the level as the callbacks see it: arrivals of
 * tx_burst frames against callbacks taking rx_burst leave all but their common
 * divisor, and within a burst of callbacks the level falls block by block. */
static size_t level_swing(const JbBlock *b) {
    return (b->tx_burst > 0 ? b->tx_burst - common_divisor(b->tx_burst, b->rx_burst) : 0) + b->rx_extra;
}

/* The level right now that amounts to the wanted average: the time since the
 * last arrival tells how far the level has come down from its peak. */
static size_t level_now(const JitterBuf *jb, const JbBlock *b) {
    uint64_t bits = ATOMIC_LOAD_ACQ(&jb->tx_arrival);
    double   arrival;
    memcpy(&arrival, &bits, sizeof(arrival));
    size_t step  = common_divisor(b->tx_burst, b->frames);
    size_t swing = b->tx_burst - step;
    double since = fmax(0.0, (b->now - arrival) * (double)jb->sample_rate);
    size_t down  = since < (double)swing ? (size_t)since / step * step : swing;
    return b->want + swing / 2 - down;
}

/* A surplus of this size is skipped.  Skipping is audible, so tolerate less than
 * one step in which the level moves (or 2 ms with tiny blocks).  Drift
 * compensation removes a surplus inaudibly and only needs help with a large
 * one; beyond some 5 ms more it would have to bend the pitch too far. */
static size_t skip_limit(const JitterBuf *jb, size_t step) {
    size_t limit = (size_t)jb->sample_rate / 500u;
    if (limit < step) limit = step;
    size_t more = (size_t)jb->sample_rate / 187u; /* 256 frames at 48 kHz */
    if (more > limit) more = limit;
    return jb->compensated ? limit + more : limit;
}

int jb_apply_reset(JitterBuf *jb) {
    if (!rb_apply_reset(&jb->rb)) return 0;
    ATOMIC_STORE_INT(&jb->playing, 0);
    reset_trim(jb);
    return 1;
}

JbBlock jb_begin(JitterBuf *jb, size_t frames, double now) {
    JbBlock b;
    b.now    = now;
    b.frames = frames;
    b.level  = rb_available_read_frames(&jb->rb);

    /* Peak-to-peak size of the sawtooth in the buffer level caused by a
     * sender with larger blocks and/or a driver running callbacks in bursts.
     * Up to the configured jitter target the cushion absorbs it. */
    b.tx_burst = (size_t)ATOMIC_LOAD_INT(&jb->tx_burst_frames);
    b.rx_burst = burst_add(&jb->rx_burst, (uint32_t)frames, now, (double)jb->sample_rate);
    b.rx_extra = b.rx_burst > frames ? b.rx_burst - frames : 0;
    b.sawtooth = (b.tx_burst > frames ? b.tx_burst - frames : 0) + b.rx_extra;

    /* Average level before this callback takes its block.  Aiming at the
     * pre-consume level keeps the retained delay at exactly the jitter target
     * instead of an accidental extra packet.  With a sawtooth larger than the
     * target the average has to be higher, or every trough would underrun;
     * half of the configured cushion is then left at the trough. */
    b.want = jb->target_frames + frames;
    if (b.sawtooth > jb->target_frames) b.want += (b.sawtooth - jb->target_frames) / 2;
    b.skip_limit = skip_limit(jb, b.tx_burst < frames ? b.tx_burst : frames);

    /* This is the honest fill level: what the callback actually sees. */
    if (b.level < jb->level_min) jb->level_min = b.level;
    if (b.level > jb->level_max) jb->level_max = b.level;
    return b;
}

/* Prime the configured jitter target plus the first output block: the callback
 * immediately consumes one block.  After that first callback the ring (plus SRC
 * FIFO in drift mode) holds exactly the configured jitter target, regardless of
 * drift mode. */
int jb_prime(JitterBuf *jb, JbBlock *b) {
    size_t start = b->want + b->sawtooth / 2; /* the peak right after an arrival */
    if (b->level < start) return 0;

    /* Nothing is playing yet, so drop any surplus right here: later it takes an
     * audible skip or many seconds of drift trim.  A whole block too much is a
     * backlog (after a stall, everything held up arrives at once); less is left
     * over when the sender's blocks do not match ours. */
    size_t keep = start;
    if (b->level < start + b->frames) {
        keep = b->level;
        if (b->rx_extra == 0 && b->tx_burst > 0) keep = level_now(jb, b);
    }
    if (b->level > keep) {
        size_t dropped = rb_skip(&jb->rb, b->level - keep);
        b->level -= dropped;
        jb->skipped += dropped;
    }
    reset_trim(jb);
    ATOMIC_STORE_INT(&jb->playing, 1);
    return 1;
}

size_t jb_surplus(JitterBuf *jb, const JbBlock *b, size_t level) {
    jb->trim_sum += (double)level;
    jb->trim_count++;
    double average = jb->trim_sum / (double)jb->trim_count;
    double seconds = (double)jb->trim_count * (double)b->frames / (double)jb->sample_rate;
    int    backlog = seconds >= TRIM_BACKLOG_S && average >= (double)(b->want + 2 * b->skip_limit);
    if (seconds < TRIM_WINDOW_S && !backlog) return 0;
    reset_trim(jb);
    if (average < (double)(b->want + b->skip_limit)) return 0;

    /* The surplus may be gone again by now: never cut into the cushion. */
    size_t surplus = (size_t)(average - (double)b->want);
    size_t trough  = b->want - level_swing(b) / 2;
    size_t above   = level > trough ? level - trough : 0;
    if (surplus > above) surplus = above;
    return 2 * surplus >= b->skip_limit ? surplus : 0;
}

size_t jb_read(JitterBuf *jb, int32_t *interleaved, size_t n, size_t *skip) {
    size_t channels = (size_t)jb->channels;
    if (*skip > 0 && n + *skip > rb_available_read_frames(&jb->rb)) *skip = 0;
    if (*skip == 0) return rb_read_interleaved(&jb->rb, interleaved, n);

    const int32_t *current = jb->fade_buf, *later;
    if (*skip < n) { /* both parts overlap */
        rb_read_interleaved(&jb->rb, jb->fade_buf, n + *skip);
        later = jb->fade_buf + *skip * channels;
    } else {
        int32_t *second = jb->fade_buf + jb->max_read * channels;
        rb_read_interleaved(&jb->rb, jb->fade_buf, n);
        rb_skip(&jb->rb, *skip - n);
        rb_read_interleaved(&jb->rb, second, n);
        later = second;
    }
    /* The destination may be fade_buf itself: `later` is always ahead of what is
     * written. */
    for (size_t i = 0; i < n; i++) {
        double g = (double)(i + 1) / (double)(n + 1);
        for (size_t ch = 0; ch < channels; ch++) {
            size_t k       = i * channels + ch;
            interleaved[k] = (int32_t)((double)current[k] + g * ((double)later[k] - (double)current[k]));
        }
    }
    jb->skipped += *skip;
    return n;
}

size_t jb_read_planar(JitterBuf *jb, int32_t *const *planar, size_t n, size_t *skip) {
    if (*skip == 0) return rb_read(&jb->rb, planar, n);
    size_t read = jb_read(jb, jb->fade_buf, n, skip);
    for (size_t i = 0; i < read; i++) {
        for (int ch = 0; ch < jb->channels; ch++) {
            planar[ch][i] = jb->fade_buf[i * (size_t)jb->channels + (size_t)ch];
        }
    }
    return read;
}

void jb_stop(JitterBuf *jb) {
    ATOMIC_STORE_INT(&jb->playing, 0);
}
