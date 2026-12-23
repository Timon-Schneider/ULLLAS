#ifndef ULLLAS_SAMPLE_CONV_H
#define ULLLAS_SAMPLE_CONV_H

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

#endif
