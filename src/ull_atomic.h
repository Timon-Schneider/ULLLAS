#ifndef ULLLAS_ULL_ATOMIC_H
#define ULLLAS_ULL_ATOMIC_H

#include <stdint.h>

/*
 * Small portable atomic helpers for the receiver/audio SPSC paths.
 * GCC/Clang use __atomic intrinsics; MSVC uses Interlocked*.
 */
#if defined(__GNUC__) || defined(__clang__)

#define ULL_ATOMIC_LOAD_ACQ(p)       __atomic_load_n((p), __ATOMIC_ACQUIRE)
#define ULL_ATOMIC_LOAD_RELAXED(p)   __atomic_load_n((p), __ATOMIC_RELAXED)
#define ULL_ATOMIC_STORE_REL(p, v)   __atomic_store_n((p), (v), __ATOMIC_RELEASE)
#define ULL_ATOMIC_STORE_RELAXED(p, v) __atomic_store_n((p), (v), __ATOMIC_RELAXED)
#define ULL_ATOMIC_EXCHANGE(p, v)    __atomic_exchange_n((p), (v), __ATOMIC_ACQ_REL)
#define ULL_ATOMIC_ADD(p, v)         __atomic_fetch_add((p), (v), __ATOMIC_RELAXED)

static inline int32_t ull_atomic_load_i32_acquire(const int32_t *p) {
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}
static inline int32_t ull_atomic_load_i32_relaxed(const int32_t *p) {
    return __atomic_load_n(p, __ATOMIC_RELAXED);
}
static inline void ull_atomic_store_i32_release(int32_t *p, int32_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}
static inline void ull_atomic_store_i32_relaxed(int32_t *p, int32_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELAXED);
}
static inline int32_t ull_atomic_exchange_i32(int32_t *p, int32_t v) {
    return __atomic_exchange_n(p, v, __ATOMIC_ACQ_REL);
}
static inline int32_t ull_atomic_add_i32(int32_t *p, int32_t v) {
    return __atomic_fetch_add(p, v, __ATOMIC_RELAXED);
}

static inline uint32_t ull_atomic_load_u32_acquire(const uint32_t *p) {
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}
static inline uint32_t ull_atomic_load_u32_relaxed(const uint32_t *p) {
    return __atomic_load_n(p, __ATOMIC_RELAXED);
}
static inline void ull_atomic_store_u32_release(uint32_t *p, uint32_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}
static inline void ull_atomic_store_u32_relaxed(uint32_t *p, uint32_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELAXED);
}
static inline uint32_t ull_atomic_exchange_u32(uint32_t *p, uint32_t v) {
    return __atomic_exchange_n(p, v, __ATOMIC_ACQ_REL);
}
static inline uint32_t ull_atomic_add_u32(uint32_t *p, uint32_t v) {
    return __atomic_fetch_add(p, v, __ATOMIC_RELAXED);
}

static inline int64_t ull_atomic_load_i64_acquire(const int64_t *p) {
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}
static inline int64_t ull_atomic_load_i64_relaxed(const int64_t *p) {
    return __atomic_load_n(p, __ATOMIC_RELAXED);
}
static inline void ull_atomic_store_i64_release(int64_t *p, int64_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}
static inline void ull_atomic_store_i64_relaxed(int64_t *p, int64_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELAXED);
}
static inline int64_t ull_atomic_exchange_i64(int64_t *p, int64_t v) {
    return __atomic_exchange_n(p, v, __ATOMIC_ACQ_REL);
}

static inline uint64_t ull_atomic_load_u64_acquire(const uint64_t *p) {
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}
static inline uint64_t ull_atomic_load_u64_relaxed(const uint64_t *p) {
    return __atomic_load_n(p, __ATOMIC_RELAXED);
}
static inline void ull_atomic_store_u64_release(uint64_t *p, uint64_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}
static inline void ull_atomic_store_u64_relaxed(uint64_t *p, uint64_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELAXED);
}
static inline uint64_t ull_atomic_exchange_u64(uint64_t *p, uint64_t v) {
    return __atomic_exchange_n(p, v, __ATOMIC_ACQ_REL);
}
static inline uint64_t ull_atomic_add_u64(uint64_t *p, uint64_t v) {
    return __atomic_fetch_add(p, v, __ATOMIC_RELAXED);
}

#elif defined(_MSC_VER)

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

static inline int32_t ull_atomic_load_i32_acquire(const int32_t *p) {
    return (int32_t)InterlockedExchangeAdd((volatile LONG *)p, 0);
}
static inline int32_t ull_atomic_load_i32_relaxed(const int32_t *p) {
    return *(const volatile int32_t *)p;
}
static inline void ull_atomic_store_i32_release(int32_t *p, int32_t v) {
    InterlockedExchange((volatile LONG *)p, (LONG)v);
}
static inline void ull_atomic_store_i32_relaxed(int32_t *p, int32_t v) {
    *(volatile int32_t *)p = v;
}
static inline int32_t ull_atomic_exchange_i32(int32_t *p, int32_t v) {
    return (int32_t)InterlockedExchange((volatile LONG *)p, (LONG)v);
}
static inline int32_t ull_atomic_add_i32(int32_t *p, int32_t v) {
    return (int32_t)InterlockedExchangeAdd((volatile LONG *)p, (LONG)v);
}

static inline uint32_t ull_atomic_load_u32_acquire(const uint32_t *p) {
    return (uint32_t)InterlockedExchangeAdd((volatile LONG *)p, 0);
}
static inline uint32_t ull_atomic_load_u32_relaxed(const uint32_t *p) {
    return *(const volatile uint32_t *)p;
}
static inline void ull_atomic_store_u32_release(uint32_t *p, uint32_t v) {
    InterlockedExchange((volatile LONG *)p, (LONG)v);
}
static inline void ull_atomic_store_u32_relaxed(uint32_t *p, uint32_t v) {
    *(volatile uint32_t *)p = v;
}
static inline uint32_t ull_atomic_exchange_u32(uint32_t *p, uint32_t v) {
    return (uint32_t)InterlockedExchange((volatile LONG *)p, (LONG)v);
}
static inline uint32_t ull_atomic_add_u32(uint32_t *p, uint32_t v) {
    return (uint32_t)InterlockedExchangeAdd((volatile LONG *)p, (LONG)v);
}

static inline int64_t ull_atomic_load_i64_acquire(const int64_t *p) {
    return (int64_t)InterlockedExchangeAdd64((volatile LONG64 *)p, 0);
}
static inline int64_t ull_atomic_load_i64_relaxed(const int64_t *p) {
    return *(const volatile int64_t *)p;
}
static inline void ull_atomic_store_i64_release(int64_t *p, int64_t v) {
    InterlockedExchange64((volatile LONG64 *)p, (LONG64)v);
}
static inline void ull_atomic_store_i64_relaxed(int64_t *p, int64_t v) {
    *(volatile int64_t *)p = v;
}
static inline int64_t ull_atomic_exchange_i64(int64_t *p, int64_t v) {
    return (int64_t)InterlockedExchange64((volatile LONG64 *)p, (LONG64)v);
}

static inline uint64_t ull_atomic_load_u64_acquire(const uint64_t *p) {
    return (uint64_t)InterlockedExchangeAdd64((volatile LONG64 *)p, 0);
}
static inline uint64_t ull_atomic_load_u64_relaxed(const uint64_t *p) {
    return *(const volatile uint64_t *)p;
}
static inline void ull_atomic_store_u64_release(uint64_t *p, uint64_t v) {
    InterlockedExchange64((volatile LONG64 *)p, (LONG64)v);
}
static inline void ull_atomic_store_u64_relaxed(uint64_t *p, uint64_t v) {
    *(volatile uint64_t *)p = v;
}
static inline uint64_t ull_atomic_exchange_u64(uint64_t *p, uint64_t v) {
    return (uint64_t)InterlockedExchange64((volatile LONG64 *)p, (LONG64)v);
}
static inline uint64_t ull_atomic_add_u64(uint64_t *p, uint64_t v) {
    return (uint64_t)InterlockedExchangeAdd64((volatile LONG64 *)p, (LONG64)v);
}

#else
#error "Unsupported compiler for ull_atomic.h"
#endif

static inline long long ull_atomic_load_ll_acquire(const long long *p) {
    return (long long)ull_atomic_load_i64_acquire((const int64_t *)p);
}
static inline void ull_atomic_store_ll_release(long long *p, long long v) {
    ull_atomic_store_i64_release((int64_t *)p, (int64_t)v);
}

#endif
