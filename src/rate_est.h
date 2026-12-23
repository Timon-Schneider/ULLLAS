#ifndef ULLLAS_RATE_EST_H
#define ULLLAS_RATE_EST_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Time-windowed least-squares clock-rate estimator.
 *
 * Fits frame counter versus arrival time over a fixed wall-clock window, so
 * the estimate does not depend on the callback/buffer size and still tracks
 * thermal clock ramps quickly.  Scheduling and network delays only ever make
 * a sample late, never early; keeping the least-delayed sample of every
 * RATE_BIN_S therefore removes most of the noise (Wi-Fi jitter, bursty ASIO
 * callbacks) before the fit and bounds its cost. */
#define RATE_WINDOW_S       4.0
#define RATE_MIN_SPAN_S     0.25
#define RATE_MIN_POINTS     8
#define RATE_BIN_S          0.040
#define RATE_RECALC_S       0.10
#define RATE_MAX_POINTS     128 /* > RATE_WINDOW_S / RATE_BIN_S */
/* A lasting step (device dropout) needs this many samples on either side and
 * has to improve the fit this much (F statistic) to be taken for one. */
#define RATE_STEP_POINTS    3
#define RATE_STEP_MIN_F     60.0
/* Counter and clock disagreeing by more than this is a discontinuity (sender
 * restart, stray packet, stalled device), not jitter: start over. */
#define RATE_MAX_SKEW_S     1.0

typedef struct {
    double t[RATE_MAX_POINTS];
    double f[RATE_MAX_POINTS];
    int    head;           /* oldest slot when count == RATE_MAX_POINTS */
    int    count;

    int    have_last;
    double last_t, last_f; /* newest accepted sample */
    double bin_start;      /* least-delayed sample of the open bin */
    double bin_t, bin_f;

    double last_calc_t;
    double rate;           /* measured / nominal */
    double slope_unc_ppm;
    double fit_t, fit_f;   /* point on the fitted line: frame position at fit_t */
    int    valid;
} RateEstimator;

void rate_reset(RateEstimator *e);

/* Add one observation: `frames` had been produced/consumed at time `t` (s).
 * Allocation-free and O(RATE_MAX_POINTS) at most every RATE_RECALC_S. */
void rate_add(RateEstimator *e, uint64_t frames, double t, double nominal_rate);

/* Frame position at time `t` according to the fit, i.e. free of the delay of
 * individual samples. Only meaningful while e->valid. */
double rate_position(const RateEstimator *e, double t, double nominal_rate);

/* A running clock in short: at time `t` it stood at frame `pos`, advancing
 * `rate` times the nominal rate.  unc_ppm < 0: not known (yet). */
typedef struct {
    double rate, unc_ppm, t, pos;
} ClockFix;

ClockFix rate_fix(const RateEstimator *e);
/* Where the clock stands at time `t`. */
double clock_position(const ClockFix *c, double t, double nominal_rate);

#ifdef __cplusplus
}
#endif

#endif
