#ifndef ULLLAS_RINGBUFFER_H
#define ULLLAS_RINGBUFFER_H

#include <stdint.h>
#include <stddef.h>

/*
 * Single-producer / single-consumer lock-free ring buffer for audio frames.
 *
 * The buffer stores whole frames (channels * int32 per frame). Frame
 * indices are atomic uint64; the producer only writes write_frames and
 * reads read_frames; the consumer is symmetric. write_frames and
 * read_frames live on dedicated cache lines to avoid false sharing - the
 * v1 implementation packed them adjacent in the struct which made every
 * audio callback bounce the line back and forth with the network thread.
 *
 * Capacity is rounded up to a power of two frames so the index modulus is
 * a bit-mask. Because frames are stored intact (not as a flat int32 array)
 * the buffer no longer corrupts samples for non-power-of-two channel
 * counts the way v1 did.
 */

#if defined(__cplusplus)
#define ULLLAS_ALIGNAS(x) alignas(x)
#elif defined(_MSC_VER)
#define ULLLAS_ALIGNAS(x) __declspec(align(x))
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define ULLLAS_ALIGNAS(x) _Alignas(x)
#else
#define ULLLAS_ALIGNAS(x)
#endif

#define ULLLAS_CACHE_LINE 64

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Read-only after init - producer and consumer both read these. */
    int32_t *buffer;
    size_t   frame_count;
    size_t   mask;
    int      channels;

    /* Producer-modified, consumer-read. Padded onto its own cache line. */
    ULLLAS_ALIGNAS(ULLLAS_CACHE_LINE) uint64_t write_frames;
    uint64_t reset_mark;  /* frames before this index belong to a discarded stream */
    uint64_t reset_count; /* bumped after reset_mark is published */
    char _pad_after_write[ULLLAS_CACHE_LINE - 3 * sizeof(uint64_t)];

    /* Consumer-modified, producer-read. */
    ULLLAS_ALIGNAS(ULLLAS_CACHE_LINE) uint64_t read_frames;
    uint64_t resets_applied; /* consumer-private */
    char _pad_after_read[ULLLAS_CACHE_LINE - 2 * sizeof(uint64_t)];
} RingBuffer;

int  rb_init(RingBuffer *rb, size_t capacity_frames, int channels);
void rb_destroy(RingBuffer *rb);

/* Frame-counted accessors. Callers always speak frames now. */
size_t rb_available_read_frames(const RingBuffer *rb);
size_t rb_available_write_frames(const RingBuffer *rb);

/* Planar write (channel[ch][i] = sample). Returns frames actually written. */
size_t rb_write(RingBuffer *rb, const int32_t *const *channels, size_t frames);

/* Planar read. Returns frames actually read. */
size_t rb_read(RingBuffer *rb, int32_t *const *channels, size_t frames);

/* Interleaved variants: src/dst is laid out frame-by-frame
 * (ch0,ch1,...,chN-1, ch0,ch1,...). Used by the network thread + FEC. */
size_t rb_write_interleaved(RingBuffer *rb, const int32_t *src, size_t frames);
size_t rb_read_interleaved(RingBuffer *rb, int32_t *dst, size_t frames);

/* Consumer: drop up to `frames` of the oldest audio. Returns frames dropped. */
size_t rb_skip(RingBuffer *rb, size_t frames);

/* Discard everything written so far without the producer ever touching the
 * consumer's read index: the producer marks the position, the consumer jumps
 * there the next time it calls rb_apply_reset() (returns 1 if it did). Frames
 * written after the request are kept. */
void rb_request_reset(RingBuffer *rb); /* producer side */
int  rb_apply_reset(RingBuffer *rb);   /* consumer side */

#ifdef __cplusplus
}
#endif

#endif
