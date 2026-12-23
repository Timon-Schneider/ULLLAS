#ifndef ULLLAS_ATOMICS_H
#define ULLLAS_ATOMICS_H

/* Minimal acquire/release helpers shared by the lock-free audio paths.
 * 64-bit indices use the plain macros, int flags the *_INT variants. */

#include <stdint.h>

#if defined(__GNUC__) || defined(__clang__)
#define ATOMIC_LOAD_ACQ(p)       __atomic_load_n((p), __ATOMIC_ACQUIRE)
#define ATOMIC_LOAD_RELAXED(p)   __atomic_load_n((p), __ATOMIC_RELAXED)
#define ATOMIC_STORE_REL(p, v)   __atomic_store_n((p), (v), __ATOMIC_RELEASE)
#define ATOMIC_FENCE()           __atomic_thread_fence(__ATOMIC_SEQ_CST)
#define ATOMIC_LOAD_INT(p)       __atomic_load_n((p), __ATOMIC_ACQUIRE)
#define ATOMIC_STORE_INT(p, v)   __atomic_store_n((p), (v), __ATOMIC_RELEASE)
#elif defined(_MSC_VER)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
static __inline uint64_t ulllas_atomic_load64(const uint64_t *p) {
    return (uint64_t)InterlockedExchangeAdd64((volatile LONG64 *)p, 0);
}
static __inline void ulllas_atomic_store64(uint64_t *p, uint64_t v) {
    InterlockedExchange64((volatile LONG64 *)p, (LONG64)v);
}
#define ATOMIC_LOAD_ACQ(p)       ulllas_atomic_load64(p)
#define ATOMIC_LOAD_RELAXED(p)   (*(const volatile uint64_t *)(p))
#define ATOMIC_STORE_REL(p, v)   ulllas_atomic_store64((p), (v))
#define ATOMIC_FENCE()           MemoryBarrier()
#define ATOMIC_LOAD_INT(p)       ((int)InterlockedExchangeAdd((volatile LONG *)(p), 0))
#define ATOMIC_STORE_INT(p, v)   ((void)InterlockedExchange((volatile LONG *)(p), (LONG)(v)))
#else
#error Unsupported compiler for atomics
#endif

#endif
