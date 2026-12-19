#ifndef ULLLAS_DRIFT_SRC_H
#define ULLLAS_DRIFT_SRC_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* C port of zita-resampler's VResampler (variable-ratio polyphase FIR).
 * All coefficient tables and state buffers are allocated in init (outside
 * the realtime path); process performs no allocation, locks, or syscalls. */

#define DRIFT_SRC_NPHASE      120
#define DRIFT_SRC_MIN_HL      8
#define DRIFT_SRC_MAX_HL      96
#define DRIFT_SRC_DEFAULT_HL  32
#define DRIFT_SRC_INPUT_MARGIN 32

typedef struct {
    int     channels;
    int     hl;          /* half filter length */
    int     inmax;       /* max input frames buffered before memmove */
    float  *ctab;        /* (NPHASE + 1) * hl polyphase coefficients */
    float  *buff;        /* channels * (2*hl + inmax) interleaved-by-channel */
    float  *c1;          /* hl combined left coefficients */
    float  *c2;          /* hl combined right coefficients */

    unsigned index;
    unsigned nread;
    unsigned nzero;
    double   ratio;      /* base output/input ratio */
    double   phase;      /* current phase in [0, NPHASE) */
    double   pstep;      /* current phase step */
    double   qstep;      /* target phase step */
    double   wstep;      /* ratio smoothing step */
    int      initialized;
} DriftSrc;

int  drift_src_init(DriftSrc *s, int channels);
int  drift_src_init_ex(DriftSrc *s, int channels, double ratio, int hl);
void drift_src_destroy(DriftSrc *s);
int  drift_src_reset(DriftSrc *s);
void drift_src_prefill(DriftSrc *s);
void drift_src_set_ratio(DriftSrc *s, double r);
void drift_src_set_rrfilt(DriftSrc *s, double t);
double drift_src_inpdist(const DriftSrc *s);
int  drift_src_inpsize(const DriftSrc *s);

/* zita-style pointer/count process API.
 * *in_data == NULL inserts zero input frames for *in_count.
 * *out_data == NULL consumes input/output phases without writing samples.
 * All four values are advanced to reflect unused input/output. */
void drift_src_process(DriftSrc *s,
                       const float **in_data, unsigned *in_count,
                       float **out_data, unsigned *out_count);

#ifdef __cplusplus
}
#endif

#endif
