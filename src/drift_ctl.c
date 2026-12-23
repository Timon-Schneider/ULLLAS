#include "drift_ctl.h"

#include <math.h>
#include <string.h>

/*
 * The ratio is output frames per input frame: above 1 playback takes less from
 * the buffer and the level rises.  Any error of the ratio adds up in the level;
 * 100 ppm are 4.8 frames per second at 48 kHz.
 *
 * Four stages, each working only on the result of the one before:
 *
 *   1. level    How much audio is buffered on average?
 *   2. feed     How do the two clocks compare?  Playing at exactly this ratio
 *               holds the level, wherever it is.
 *   3. trim     How far is the level off?  Adds a small correction to the ratio
 *               to bring it back.
 *   4. ratio    Get there without an audible jump.
 *
 * Every constant below belongs to one stage.  Where a value depends on another
 * one, its comment says so.  All times are in seconds and all levels relative to
 * the block size, so the values hold for any sample rate and buffer size.
 */

/* ---- 1. level ----------------------------------------------------------- */

/* Must stay well below TRIM_TAU_S, which acts on the averaged level: if the
 * average lags too far behind, the trim overshoots the target. */
#define LEVEL_TAU_S 1.0

/* ---- 2. feed ------------------------------------------------------------ */

/* Clock estimates less certain than this are not used at all.  Scheduling
 * jitter or a stalled thread biases them by thousands of ppm for a moment; the
 * last good ratio plus the trim is better than chasing that. */
#define FEED_MAX_UNC_PPM 60.0
#define FEED_TAU_S       0.25
/* Clocks this close count as identical, which keeps a synchronised pair
 * bit-exact.  Any real error snapped to zero is left to the trim, and that only
 * reacts once the level is off by a good part of a block. */
#define FEED_SAME 5e-6

/* ---- 3. trim ------------------------------------------------------------ */

/* An error is removed at 1/TRIM_TAU_S of its size per second, but bending the
 * pitch by no more than TRIM_MAX (less than one cent). */
#define TRIM_TAU_S 3.0
#define TRIM_MAX   0.0005
/* In blocks.  Packets arriving against blocks being played move the level by up
 * to one block all the time.  A surplus up to TRIM_IGNORE is not trimmed at all.
 * What exceeds TRIM_NATURAL cannot be explained that way and is removed at the
 * full 1/TRIM_TAU_S, even if that takes more than TRIM_MAX. */
#define TRIM_IGNORE  0.10
#define TRIM_NATURAL 0.80
/* The offset that remains within TRIM_NATURAL is removed slowly.  This correction
 * grows by CENTRE_GAIN frames/s per second and block of offset and decays with
 * CENTRE_TAU_S.  It is therefore never more than their product times
 * TRIM_NATURAL, i.e. 5 frames/s, and cannot wind up. */
#define CENTRE_GAIN  1.25
#define CENTRE_TAU_S 5.0

/* ---- 4. ratio ----------------------------------------------------------- */

/* Smooths what is left of the estimators' ripple.  The limit per second only
 * matters when the first clock estimate comes in or a clock changes abruptly. */
#define RATIO_TAU_S    0.15
#define RATIO_MAX_SLEW 0.01
/* Close enough to 1 to switch the converter to bit-exact passthrough. */
#define RATIO_SAME 1e-9

static double clamp(double x, double lo, double hi) {
    return x < lo ? lo : x > hi ? hi : x;
}

/* One step of dt seconds of a first-order low-pass. */
static double smooth(double value, double input, double dt, double tau) {
    return value + (1.0 - exp(-dt / tau)) * (input - value);
}

/* ----------------------------------------------------------------------
 *  The stages
 * ---------------------------------------------------------------------- */

static int clock_usable(const ClockFix *clock) {
    return clock->unc_ppm >= 0.0 && clock->unc_ppm < FEED_MAX_UNC_PPM;
}

/* The level only changes in whole packets and depends on where the callback
 * falls between two arrivals.  With both clocks known, replace it by its average
 * over all phases: the average write position at the jitter-free time of this
 * callback.  Returns 0 if the result is beyond what the packet grid can explain. */
static int average_over_phase(const DriftCtl *c, const DriftInput *in, double *level) {
    const JbBlock *b       = &in->block;
    double         late    = clock_position(&in->rx, b->now, c->sample_rate) - (double)in->played;
    double         write   = clock_position(&in->tx, b->now, c->sample_rate);
    double         read    = (double)in->read - (double)in->held;
    double         average = write - late - read + 0.5 * (double)b->rx_extra;
    if (!(fabs(average - *level) <= (double)(b->tx_burst + b->rx_burst))) return 0;
    *level = average;
    return 1;
}

static void update_level(DriftCtl *c, const DriftInput *in, int clocks_usable, double dt) {
    /* What waits in the converter counts as well.  With the jitter buffer alone
     * the level always looks too low, which bends the pitch. */
    double level    = (double)in->block.level + (double)in->held;
    int    averaged = clocks_usable && average_over_phase(c, in, &level);
    if (!c->level_known) {
        /* Playback starts at the peak of the sawtooth. */
        c->level       = averaged ? level : level - 0.5 * (double)in->block.sawtooth;
        c->level_known = 1;
    }
    c->level_seen = level;
    c->level      = smooth(c->level, level, dt, LEVEL_TAU_S);
}

/* The first estimate counts at once: otherwise a large difference between the
 * clocks would fill or drain the buffer while the average catches up. */
static void update_feed(DriftCtl *c, const DriftInput *in, double dt) {
    double feed = in->rx.rate / in->tx.rate;
    if (fabs(feed - 1.0) < FEED_SAME) feed = 1.0;
    if (!(feed >= 1.0 - DRIFT_MAX_RATIO_DEV && feed <= 1.0 + DRIFT_MAX_RATIO_DEV)) return;
    c->feed       = c->feed_known ? smooth(c->feed, feed, dt, FEED_TAU_S) : feed;
    c->feed_known = 1;
}

/* Correction of the ratio for `missing` frames (negative: surplus).
 *
 * A deficit is trimmed from the first frame on: with --jitter 1 the whole reserve
 * is needed to get across a packet that arrives late.  A surplus is given more
 * time.  From skip_limit on the jitter buffer is about to skip it; bending the
 * pitch further for that moment would be audible and gain nothing. */
static double trim(const DriftCtl *c, double missing, double skip_limit) {
    double per_frame = 1.0 / (c->sample_rate * TRIM_TAU_S);
    if (missing > 0.0) return fmin(per_frame * missing, TRIM_MAX);

    double surplus = -missing;
    double gentle  = fmin(per_frame * (surplus - TRIM_IGNORE * c->block), TRIM_MAX);
    double firm    = per_frame * (fmin(surplus, skip_limit) - TRIM_NATURAL * c->block);
    return -fmax(fmax(gentle, firm), 0.0);
}

/* Next value of the slow correction. */
static double centre(const DriftCtl *c, double missing, double dt) {
    double natural = TRIM_NATURAL * c->block;
    double gain    = CENTRE_GAIN / (c->sample_rate * c->block);
    return c->centre + (gain * clamp(missing, -natural, natural) - c->centre / CENTRE_TAU_S) * dt;
}

static void update_ratio(DriftCtl *c, double wanted, double dt) {
    double most  = RATIO_MAX_SLEW * dt;
    double ratio = smooth(c->ratio, wanted, dt, RATIO_TAU_S);
    ratio        = clamp(ratio, c->ratio - most, c->ratio + most);
    c->ratio     = fabs(ratio - 1.0) < RATIO_SAME ? 1.0 : ratio;
}

/* ----------------------------------------------------------------------
 *  Interface
 * ---------------------------------------------------------------------- */

void drift_ctl_init(DriftCtl *c, int sample_rate, int block_frames) {
    memset(c, 0, sizeof(*c));
    c->sample_rate = (double)sample_rate;
    c->block       = (double)block_frames;
    drift_ctl_reset(c);
}

void drift_ctl_reset(DriftCtl *c) {
    c->ratio       = 1.0;
    c->feed        = 1.0;
    c->centre      = 0.0;
    c->level_known = 0;
    c->feed_known  = 0;
}

void drift_ctl_pause(DriftCtl *c) {
    c->level_known = 0;
}

void drift_ctl_skipped(DriftCtl *c, size_t frames) {
    /* The average would take a while to notice that the surplus is gone. */
    c->level = c->level_seen - (double)frames;
}

double drift_ctl_step(DriftCtl *c, const DriftInput *in) {
    const double lo            = 1.0 - DRIFT_MAX_RATIO_DEV, hi = 1.0 + DRIFT_MAX_RATIO_DEV;
    double       dt            = (double)in->block.frames / c->sample_rate;
    int          clocks_usable = clock_usable(&in->tx) && clock_usable(&in->rx);

    update_level(c, in, clocks_usable, dt);
    if (clocks_usable) update_feed(c, in, dt);

    double missing = (double)in->block.want - c->level;
    double slow    = centre(c, missing, dt);
    double wanted  = clamp(c->feed + trim(c, missing, (double)in->block.skip_limit) + slow, lo, hi);
    /* No point in pushing further against the limit of the ratio. */
    if (!(wanted >= hi && missing > 0.0) && !(wanted <= lo && missing < 0.0)) c->centre = slow;

    update_ratio(c, wanted, dt);
    return c->ratio;
}
