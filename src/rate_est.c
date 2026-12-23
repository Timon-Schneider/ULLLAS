#include "rate_est.h"

#include <math.h>
#include <string.h>

void rate_reset(RateEstimator *e) {
    memset(e, 0, sizeof(*e));
    e->rate        = 1.0;
    e->last_calc_t = -1e300;
}

/* Upper median by in-place selection: O(n), no allocation.  (glibc's qsort()
 * may call malloc, which must not happen in the audio callback.) */
static double median_inplace(double *v, int n) {
    int lo = 0, hi = n - 1, k = n / 2;
    while (lo < hi) {
        double pivot = v[(lo + hi) / 2];
        int    i = lo, j = hi;
        while (i <= j) {
            while (v[i] < pivot) i++;
            while (v[j] > pivot) j--;
            if (i <= j) {
                double tmp = v[i];
                v[i++]     = v[j];
                v[j--]     = tmp;
            }
        }
        if (k <= j) hi = j;
        else if (k >= i) lo = i;
        else break;
    }
    return v[k];
}

/* Fit y = a + b*u (+ c*u^2) by least squares.   The linear model has lower
 * noise on short/clean windows; the quadratic term is enabled once the
 * window is long enough and removes the lag of a linear clock ramp. */
static int fit_model(const double *u, const double *y, int n, int quadratic,
                     double *a_out, double *b_out, double *c_out,
                     double *var_factor_out) {
    if (n < RATE_MIN_POINTS) return -1;
    double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0;
    double t0 = 0.0, t1 = 0.0, t2 = 0.0;
    for (int i = 0; i < n; i++) {
        double ui = u[i];
        double u2 = ui * ui;
        double yi = y[i];
        s0 += 1.0;
        s1 += ui;
        s2 += u2;
        s3 += u2 * ui;
        s4 += u2 * u2;
        t0 += yi;
        t1 += ui * yi;
        t2 += u2 * yi;
    }
    if (!quadratic) {
        double det = s0 * s2 - s1 * s1;
        if (fabs(det) < 1e-12) return -1;
        double b = (s0 * t1 - s1 * t0) / det;
        double a = (t0 - b * s1) / s0;
        *a_out = a;
        *b_out = b;
        *c_out = 0.0;
        if (var_factor_out) *var_factor_out = s0 / det;
        return 0;
    }
    double m[3][4] = {
        {s0, s1, s2, t0},
        {s1, s2, s3, t1},
        {s2, s3, s4, t2},
    };
    for (int col = 0; col < 3; col++) {
        int pivot = col;
        double best = fabs(m[col][col]);
        for (int r = col + 1; r < 3; r++) {
            double v = fabs(m[r][col]);
            if (v > best) {
                best  = v;
                pivot = r;
            }
        }
        if (best < 1e-12) return -1;
        if (pivot != col) {
            for (int c = col; c < 4; c++) {
                double tmp = m[col][c];
                m[col][c] = m[pivot][c];
                m[pivot][c] = tmp;
            }
        }
        double inv = 1.0 / m[col][col];
        for (int r = col + 1; r < 3; r++) {
            double f = m[r][col] * inv;
            for (int c = col; c < 4; c++) m[r][c] -= f * m[col][c];
        }
    }
    double coef[3];
    for (int r = 2; r >= 0; r--) {
        double v = m[r][3];
        for (int c = r + 1; c < 3; c++) v -= m[r][c] * coef[c];
        coef[r] = v / m[r][r];
    }
    double det3 = s0 * (s2 * s4 - s3 * s3) -
                  s1 * (s1 * s4 - s2 * s3) +
                  s2 * (s1 * s3 - s2 * s2);
    if (fabs(det3) < 1e-12) return -1;
    *a_out = coef[0];
    *b_out = coef[1];
    *c_out = coef[2];
    if (var_factor_out) *var_factor_out = (s0 * s4 - s2 * s2) / det3;
    return 0;
}

/* A device that drops out for a moment loses frames for good: from then on every
 * sample is late by the same amount.  Fitted as it is, that step looks like a
 * change of speed by hundreds of ppm for as long as it is in the window.  Find
 * the split for which "straight line plus one step" explains the samples best.
 * Returns its index and the step, or 0 if there is no clear one. */
static int find_step(const double *u, const double *y, int n, double *step) {
    double a, b, c, r[RATE_MAX_POINTS];
    if (n < 2 * RATE_STEP_POINTS + 2 || fit_model(u, y, n, 0, &a, &b, &c, NULL) != 0) return 0;

    double mean = 0.0, rss = 0.0, suu = 0.0;
    for (int i = 0; i < n; i++) mean += u[i] / (double)n;
    for (int i = 0; i < n; i++) {
        r[i] = y[i] - (a + b * u[i]);
        rss += r[i] * r[i];
        suu += (u[i] - mean) * (u[i] - mean);
    }
    /* Least squares with an additional 0/1 regressor, from running sums. */
    int    best = 0;
    double best_gain = 0.0, sum_r = 0.0, sum_u = 0.0;
    for (int k = n - 1; k >= RATE_STEP_POINTS; k--) {
        double m = (double)(n - k);
        sum_r += r[k];
        sum_u += u[k] - mean;
        if (n - k < RATE_STEP_POINTS) continue;
        double d = m - m * m / (double)n - sum_u * sum_u / suu;
        if (d > 1e-9 && sum_r * sum_r / d > best_gain) {
            best_gain = sum_r * sum_r / d;
            best      = k;
            *step     = sum_r / d;
        }
    }
    double rest = rss - best_gain;
    if (best == 0 || fabs(*step) < 1.0 || best_gain * (double)(n - 3) < RATE_STEP_MIN_F * rest) return 0;

    /* A real change of speed bends the line; prefer that explanation unless
     * the step is clearly the better one. */
    double qa, qb, qc, bent = 0.0;
    if (fit_model(u, y, n, 1, &qa, &qb, &qc, NULL) != 0) return best;
    for (int i = 0; i < n; i++) {
        double q = y[i] - (qa + qb * u[i] + qc * u[i] * u[i]);
        bent += q * q;
    }
    return rest < 0.25 * bent ? best : 0;
}

static void rate_compute(RateEstimator *e, double now, double nominal_rate) {
    if (e->count < RATE_MIN_POINTS || nominal_rate <= 0.0) return;

    int    start  = (e->count < RATE_MAX_POINTS) ? 0 : e->head;
    double cutoff = now - RATE_WINDOW_S;
    double u[RATE_MAX_POINTS];
    double y[RATE_MAX_POINTS];
    int    slot[RATE_MAX_POINTS];

    int    n = 0;
    double t_first = 0.0, t_last = 0.0;
    double y0 = 0.0;
    for (int i = 0; i < e->count; i++) {
        int    k  = (start + i) % RATE_MAX_POINTS;
        double tt = e->t[k];
        if (tt < cutoff || tt > now) continue;
        if (n == 0) {
            t_first = tt;
            y0      = e->f[k];
        }
        t_last   = tt;
        /* Normalised u in [-1, 0], with u=0 at the newest sample so the
         * quadratic coefficient removes the lag of a linear clock ramp. */
        u[n] = (tt - now) / RATE_WINDOW_S;
        y[n] = e->f[k] - y0;
        slot[n] = k;
        n++;
    }
    if (n < RATE_MIN_POINTS || (t_last - t_first) < RATE_MIN_SPAN_S) return;

    /* Move everything before a step onto the line of what came after it. */
    for (int pass = 0; pass < 4; pass++) {
        double step  = 0.0;
        int    split = find_step(u, y, n, &step);
        if (split == 0) break;
        for (int i = 0; i < split; i++) {
            y[i] += step;
            e->f[slot[i]] += step;
        }
    }

    double span = t_last - t_first;
    double a = 0.0, b = 0.0, c = 0.0;
    double var_factor = 0.0;
    int quadratic = 0;
    if (fit_model(u, y, n, 0, &a, &b, &c, &var_factor) != 0) return;
    if (span >= 1.0 && n > 4) {
        double aq = 0.0, bq = 0.0, cq = 0.0;
        double qf = 0.0;
        if (fit_model(u, y, n, 1, &aq, &bq, &cq, &qf) == 0) {
            double rss_lin = 0.0, rss_quad = 0.0;
            for (int i = 0; i < n; i++) {
                double ui = u[i];
                double rl = y[i] - (a + b * ui);
                double rq = y[i] - (aq + bq * ui + cq * ui * ui);
                rss_lin  += rl * rl;
                rss_quad += rq * rq;
            }
            double denom = rss_quad > 1e-12 ? rss_quad : 1e-12;
            double f_stat = ((rss_lin - rss_quad) / 1.0) /
                            (denom / (double)(n - 3));
            /* Use the quadratic term only when it explains a statistically
             * significant trend (a real clock ramp).  For constant clocks
             * the linear fit has lower slope noise. */
            if (f_stat > 25.0) {
                quadratic = 1;
                a = aq;
                b = bq;
                c = cq;
                var_factor = qf;
            }
        }
    }

    /* One-pass outlier guard: only pay for a robust median/MAD refit when
     * a sample is far outside the normal residual spread (e.g. a delayed
     * packet or a scheduler stall).  Clean/ramping streams stay O(N). */
    if (n >= 16) {
        double max_abs = 0.0, sumsq = 0.0;
        for (int i = 0; i < n; i++) {
            double ui = u[i];
            double r = y[i] - (a + b * ui + c * ui * ui);
            double ar = fabs(r);
            if (ar > max_abs) max_abs = ar;
            sumsq += r * r;
        }
        double rms = sqrt(sumsq / (double)n);
        if (max_abs > 5.0 * rms + 1.0) {
            double scratch[RATE_MAX_POINTS];
            for (int i = 0; i < n; i++) {
                double ui = u[i];
                scratch[i] = y[i] - (a + b * ui + c * ui * ui);
            }
            double med = median_inplace(scratch, n);
            for (int i = 0; i < n; i++) scratch[i] = fabs(scratch[i] - med);
            double mad = median_inplace(scratch, n);
            double thresh = 8.0 * 1.4826 * mad;
            if (thresh < 1.0) thresh = 1.0;

            int kept = 0;
            for (int i = 0; i < n; i++) {
                double ui = u[i];
                double r = y[i] - (a + b * ui + c * ui * ui);
                if (fabs(r) > thresh) continue;
                u[kept] = ui;
                y[kept] = y[i];
                kept++;
            }
            if (kept >= RATE_MIN_POINTS) {
                double na, nb, nc, nvf;
                if (fit_model(u, y, kept, quadratic, &na, &nb, &nc, &nvf) == 0) {
                    a = na;
                    b = nb;
                    c = nc;
                    var_factor = nvf;
                    n = kept;
                }
            }
        }
    }

    double rss = 0.0;
    for (int i = 0; i < n; i++) {
        double ui = u[i];
        double r = y[i] - (a + b * ui + c * ui * ui);
        rss += r * r;
    }
    int params = quadratic ? 3 : 2;
    double dof = (double)(n - params);
    double sigma2 = dof > 0.0 ? rss / dof : 0.0;

    /* dy/dt at the newest sample (u = 0) is b / RATE_WINDOW_S. */
    double slope = b / RATE_WINDOW_S;
    double r = slope / nominal_rate;
    if (r > 0.9 && r < 1.1) {
        double sigma_slope = (var_factor > 0.0 && sigma2 > 0.0)
                                 ? sqrt(sigma2 * var_factor) / RATE_WINDOW_S
                                 : 0.0;
        e->rate           = r;
        e->slope_unc_ppm  = sigma_slope / nominal_rate * 1e6;
        e->fit_t          = now;
        e->fit_f          = y0 + a;
        e->valid          = 1;
    }
}

static void rate_store(RateEstimator *e, double t, double f) {
    int idx;
    if (e->count < RATE_MAX_POINTS) {
        idx = e->count++;
    } else {
        idx     = e->head;
        e->head = (e->head + 1) % RATE_MAX_POINTS;
    }
    e->t[idx] = t;
    e->f[idx] = f;
}

void rate_add(RateEstimator *e, uint64_t frames, double t, double nominal_rate) {
    if (nominal_rate <= 0.0) return;
    double f = (double)frames;

    if (e->have_last) {
        double skew = (f - e->last_f) - (t - e->last_t) * nominal_rate;
        if (fabs(skew) > RATE_MAX_SKEW_S * nominal_rate) {
            rate_reset(e);
        } else if (f <= e->last_f) {
            return; /* reordered or duplicated packet */
        }
    }
    int first    = !e->have_last;
    e->have_last = 1;
    e->last_t    = t;
    e->last_f    = f;

    if (first || (t - e->bin_start) >= RATE_BIN_S) {
        if (!first) {
            rate_store(e, e->bin_t, e->bin_f);
            if ((t - e->last_calc_t) >= RATE_RECALC_S) {
                rate_compute(e, t, nominal_rate);
                e->last_calc_t = t;
            }
        }
        e->bin_start = t;
        e->bin_t     = t;
        e->bin_f     = f;
    } else if ((f - e->bin_f) > (t - e->bin_t) * nominal_rate) {
        /* Arrived earlier relative to its frame position than the current
         * candidate: less delayed, hence the better clock sample. */
        e->bin_t = t;
        e->bin_f = f;
    }
}

double rate_position(const RateEstimator *e, double t, double nominal_rate) {
    ClockFix fix = rate_fix(e);
    return clock_position(&fix, t, nominal_rate);
}

ClockFix rate_fix(const RateEstimator *e) {
    return (ClockFix){e->rate, e->valid ? e->slope_unc_ppm : -1.0, e->fit_t, e->fit_f};
}

double clock_position(const ClockFix *c, double t, double nominal_rate) {
    return c->pos + (t - c->t) * nominal_rate * c->rate;
}
