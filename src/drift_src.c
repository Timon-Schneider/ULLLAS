#include "drift_src.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static double zsinc(double x) {
    x = fabs(x);
    if (x < 1e-6) return 1.0;
    x *= M_PI;
    return sin(x) / x;
}

static double zwind(double x) {
    x = fabs(x);
    if (x >= 1.0) return 0.0;
    x *= M_PI;
    return 0.384 + 0.500 * cos(x) + 0.116 * cos(2.0 * x);
}

int drift_src_init(DriftSrc *s, int channels) {
    return drift_src_init_ex(s, channels, 1.0, DRIFT_SRC_DEFAULT_HL);
}

int drift_src_init_ex(DriftSrc *s, int channels, double ratio, int hl) {
    if (!s) return -1;
    memset(s, 0, sizeof(*s));
    if (channels < 1 || channels > 255) return -1;
    if (hl < DRIFT_SRC_MIN_HL || hl > DRIFT_SRC_MAX_HL) return -1;
    if (!(ratio > 0.0) || 64.0 * ratio < 1.0 || ratio > 64.0) return -1;

    int mi = DRIFT_SRC_INPUT_MARGIN;
    double frel = 1.0 - 2.6 / (double)hl;
    int    table_hl = hl;
    if (ratio < 1.0) {
        frel *= ratio;
        table_hl = (int)ceil((double)hl / ratio);
        mi = (int)ceil((double)mi / ratio);
    }
    if (table_hl < DRIFT_SRC_MIN_HL) table_hl = DRIFT_SRC_MIN_HL;
    if (table_hl > DRIFT_SRC_MAX_HL) table_hl = DRIFT_SRC_MAX_HL;

    int np = DRIFT_SRC_NPHASE;
    size_t ctab_n = (size_t)table_hl * (size_t)(np + 1);
    size_t buff_n = (size_t)channels * (size_t)(2 * table_hl + mi);

    s->ctab = (float *)calloc(ctab_n, sizeof(float));
    s->buff = (float *)calloc(buff_n, sizeof(float));
    s->c1   = (float *)calloc((size_t)table_hl, sizeof(float));
    s->c2   = (float *)calloc((size_t)table_hl, sizeof(float));
    if (!s->ctab || !s->buff || !s->c1 || !s->c2) {
        drift_src_destroy(s);
        return -1;
    }

    /* Build the same polyphase table layout as zita-resampler:
     * for phase j, coefficient i is stored reversed at hl - i - 1. */
    float *p = s->ctab;
    for (int j = 0; j <= np; j++) {
        double t = (double)j / (double)np;
        for (int i = 0; i < table_hl; i++) {
            p[table_hl - i - 1] = (float)(frel * zsinc(t * frel) * zwind(t / (double)table_hl));
            t += 1.0;
        }
        p += table_hl;
    }

    s->channels = channels;
    s->hl = table_hl;
    s->inmax = mi;
    s->ratio = ratio;
    s->pstep = (double)np / ratio;
    s->qstep = s->pstep;
    s->wstep = 1.0;
    s->initialized = 1;
    return drift_src_reset(s);
}

void drift_src_destroy(DriftSrc *s) {
    if (!s) return;
    free(s->ctab);
    free(s->buff);
    free(s->c1);
    free(s->c2);
    memset(s, 0, sizeof(*s));
}

int drift_src_reset(DriftSrc *s) {
    if (!s || !s->initialized) return -1;
    s->index = 0;
    s->nread = 0;
    s->nzero = 0;
    s->phase = 0.0;
    s->nread = (unsigned)(2 * s->hl);
    return 0;
}

void drift_src_prefill(DriftSrc *s) {
    if (!s || !s->initialized) return;
    s->pstep = (double)DRIFT_SRC_NPHASE / s->ratio;
    s->qstep = s->pstep;
    s->wstep = 1.0;
    drift_src_reset(s);
    const float *inp = NULL;
    unsigned    inc = (unsigned)(drift_src_inpsize(s) / 2 - 1);
    float      *outp = NULL;
    unsigned    outc = 10000u;
    drift_src_process(s, &inp, &inc, &outp, &outc);
}

void drift_src_set_ratio(DriftSrc *s, double r) {
    if (!s || !s->initialized) return;
    if (r > 16.0) r = 16.0;
    if (r < 0.95) r = 0.95;
    s->qstep = (double)DRIFT_SRC_NPHASE / (s->ratio * r);
}

void drift_src_set_rrfilt(DriftSrc *s, double t) {
    if (!s || !s->initialized) return;
    s->wstep = (t < 1.0) ? 1.0 : 1.0 - exp(-1.0 / t);
}

double drift_src_inpdist(const DriftSrc *s) {
    if (!s || !s->initialized) return 0.0;
    return (double)((int)(s->hl + 1 - (int)s->nread)) - s->phase / (double)DRIFT_SRC_NPHASE;
}

int drift_src_inpsize(const DriftSrc *s) {
    if (!s || !s->initialized) return 0;
    return 2 * s->hl;
}

void drift_src_process(DriftSrc *s,
                       const float **in_data, unsigned *in_count,
                       float **out_data, unsigned *out_count) {
    if (!s || !s->initialized) return;
    int      hl = s->hl;
    int      np = DRIFT_SRC_NPHASE;
    unsigned in = s->index;
    int      nr = (int)s->nread;
    int      nz = (int)s->nzero;
    double   ph = s->phase;
    double   dp = s->pstep;
    int      di = 2 * hl + s->inmax;
    int      nchan = s->channels;

    const float *ip = in_data ? *in_data : NULL;
    unsigned     ic = in_count ? *in_count : 0;
    float       *op = out_data ? *out_data : NULL;
    unsigned     oc = out_count ? *out_count : 0;

    float *p1 = s->buff + in;
    float *p2 = p1 + 2 * hl - nr;

    while (oc) {
        while (nr && ic) {
            if (ip) {
                for (int j = 0; j < nchan; j++) p2[(size_t)j * (size_t)di] = ip[j];
                ip += nchan;
                nz = 0;
            } else {
                for (int j = 0; j < nchan; j++) p2[(size_t)j * (size_t)di] = 0.0f;
                if (nz < 2 * hl) nz++;
            }
            p2++;
            nr--;
            ic--;
        }
        if (nr) break;

        if (op) {
            if (nz < 2 * hl) {
                int    n = (int)ph;
                float  b = (float)(ph - (double)n);
                float  a = 1.0f - b;
                if (n >= np) n = np - 1;
                const float *q1 = s->ctab + (size_t)hl * (size_t)n;
                const float *q2 = s->ctab + (size_t)hl * (size_t)(np - n);
                for (int i = 0; i < hl; i++) {
                    s->c1[i] = a * q1[i] + b * q1[i + hl];
                    s->c2[i] = a * q2[i] + b * q2[i - hl];
                }
                for (int j = 0; j < nchan; j++) {
                    const float *x1 = p1 + (size_t)j * (size_t)di;
                    const float *x2 = p2 + (size_t)j * (size_t)di;
                    float sum = 1e-20f;
                    for (int i = 0; i < hl; i++) {
                        x2--;
                        sum += *x1++ * s->c1[i] + *x2 * s->c2[i];
                    }
                    *op++ = sum - 1e-20f;
                }
            } else {
                for (int j = 0; j < nchan; j++) *op++ = 0.0f;
            }
        }
        oc--;

        double dd = s->qstep - dp;
        if (fabs(dd) < 1e-20) dp = s->qstep;
        else dp += s->wstep * dd;
        ph += dp;
        if (ph >= (double)np) {
            int adv = (int)floor(ph / (double)np);
            ph -= (double)adv * (double)np;
            nr = adv;
            in += (unsigned)adv;
            p1 += adv;
            if ((int)in >= s->inmax) {
                int n = 2 * hl - nr;
                p2 = s->buff;
                for (int j = 0; j < nchan; j++) {
                    memmove(p2 + (size_t)j * (size_t)di, p1 + (size_t)j * (size_t)di,
                            (size_t)n * sizeof(float));
                }
                in = 0;
                p1 = s->buff;
                p2 = p1 + n;
            }
        }
    }

    s->index = in;
    s->nread = (unsigned)nr;
    s->phase = ph;
    s->pstep = dp;
    s->nzero = (unsigned)nz;

    if (in_data) *in_data = ip;
    if (in_count) *in_count = ic;
    if (out_data) *out_data = op;
    if (out_count) *out_count = oc;
}
