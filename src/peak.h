#ifndef ULLLAS_PEAK_H
#define ULLLAS_PEAK_H

/* Peak level for the --verbose status line. */

#include <stddef.h>
#include <stdint.h>

/* |v| without the INT32_MIN overflow, which hid negative full scale. */
static inline int32_t peak_abs(int32_t v) {
    if (v >= 0) return v;
    return v == INT32_MIN ? INT32_MAX : -v;
}

static inline int32_t peak_of(const int32_t *samples, size_t count) {
    int32_t peak = 0;
    for (size_t i = 0; i < count; i++) {
        int32_t v = peak_abs(samples[i]);
        if (v > peak) peak = v;
    }
    return peak;
}

#endif
