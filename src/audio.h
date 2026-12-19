#ifndef ULLLAS_AUDIO_H
#define ULLLAS_AUDIO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *name;
    int max_in_channels;
    int max_out_channels;
} AudioDeviceInfo;

typedef struct {
    int      has_timing;      /* backend supplied cycle timing */
    int      has_dtime;       /* dtime_us is valid */
    uint32_t dtime_us;        /* sender: microseconds since cycle start */
    uint32_t skipped_frames;  /* frames elapsed past the nominal callback cadence */
    int      suspended;       /* JACK freewheel / device suspend */
} AudioTiming;

typedef int (*audio_callback_t)(
    const int32_t * const *inputs,
    int32_t * const *outputs,
    int nframes,
    const AudioTiming *timing,
    void *userdata
);

typedef struct AudioBackend AudioBackend;

/* Channel map contract:
 *   in_channel_map[stream_ch]  = physical input channel to capture
 *   out_channel_map[stream_ch] = physical output channel to play
 * NULL means the identity map 0..num_ch-1.  The callback always sees
 * num_in_ch / num_out_ch stream channels in stream order; the backend
 * applies the map at the hardware boundary. */
typedef struct {
    int (*init)(AudioBackend *ab, const char *device_name,
                unsigned int sample_rate, int num_in_ch, int num_out_ch,
                const int *in_channel_map, const int *out_channel_map,
                int buffer_size, audio_callback_t cb, void *userdata);
    int (*start)(AudioBackend *ab);
    int (*stop)(AudioBackend *ab);
    void (*destroy)(AudioBackend *ab);
    int (*list_devices)(AudioBackend *ab);
} AudioBackendVtable;

struct AudioBackend {
    const AudioBackendVtable *vtable;
    const char *client_name; /* optional stable client name (JACK) */
    void *ctx;
    int num_input_channels;
    int num_output_channels;
    int buffer_size;
    unsigned int sample_rate;
    int is_active;
    volatile int failed; /* set by a backend on fatal runtime error */
};

AudioBackend *audio_backend_create(const char *backend_name);

#ifdef __cplusplus
}
#endif

#endif
