#ifndef ULLLAS_SAMPLE_CONV_H
#define ULLLAS_SAMPLE_CONV_H

#include <stddef.h>
#include <stdint.h>

/* Float [-1, 1] to top-aligned int32.  2^31 itself does not fit an int32: on
 * x86 converting it yields INT32_MIN, turning a clipped positive peak into a
 * full-scale negative one.  NaN becomes silence. */
static inline int32_t sample_from_float(double f) {
    double v = f * 2147483648.0;
    if (v >= 2147483647.0) return INT32_MAX;
    if (v > -2147483648.0) return (int32_t)v;
    return v <= -2147483648.0 ? INT32_MIN : 0;
}

/* Reduce top-aligned samples to their upper `bits` (16 to 24).
 *
 * Cutting off the rest would distort: the error follows the signal, and quiet
 * passages of a 16-bit stream turn harsh.  Triangular dither makes it a constant,
 * faint noise instead.  Audio that has no more bits than that anyway, silence
 * included, stays untouched.  *rng is any state other than 0. */
static inline void sample_reduce(const int32_t *in, int32_t *out, size_t count, int bits, uint32_t *rng) {
    const uint32_t rest = 0xFFFFFFFFu >> bits;
    const int64_t  step = (int64_t)rest + 1;
    const int64_t  top  = INT32_MAX - (int64_t)rest;
    uint32_t       used = 0, r = *rng;
    for (size_t i = 0; i < count; i++) used |= (uint32_t)in[i];
    int exact = (used & rest) == 0;
    for (size_t i = 0; i < count; i++) {
        if (exact) {
            out[i] = in[i];
            continue;
        }
        r ^= r << 13;
        r ^= r >> 17;
        r ^= r << 5;
        /* The difference of two uniform numbers of up to one step. */
        int64_t noise = ((int64_t)(r >> 16) - (int64_t)(r & 0xFFFFu)) * step / 65536;
        int64_t v     = in[i] + noise + step / 2;
        if (v > top) v = top;
        if (v < INT32_MIN) v = INT32_MIN;
        out[i] = (int32_t)((uint32_t)(int32_t)v & ~rest);
    }
    *rng = r;
}

#endif
