#include "jack_backend.h"
#include "atomics.h"
#include "sample_conv.h"

#ifdef HAS_JACK

#include <jack/jack.h>
#include <algorithm>
#include <chrono>
#include <new>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <thread>
#include <vector>

/*
 * JACK's process callback is hard real-time: no allocation, no syscalls,
 * no locks. v1 called std::vector::assign/resize every callback, which
 * allocates the first time and on any size change. v2 pre-allocates all
 * scratch arrays at init and just memcpy/memset in the callback.
 */
struct JackContext {
    jack_client_t *client;
    std::vector<jack_port_t *> in_ports;
    std::vector<jack_port_t *> out_ports;
    audio_callback_t user_callback;
    void *user_data;
    int num_in_ch;
    int num_out_ch;
    int buffer_size;
    std::vector<int> in_map;
    std::vector<int> out_map;
    bool auto_connect;
    bool active;

    /* Sized once in init; never resized inside the callback. */
    int32_t *in_scratch;     /* num_in_ch * buffer_size */
    int32_t *out_scratch;    /* num_out_ch * buffer_size */
    int32_t **in_ptrs;       /* num_in_ch entries */
    int32_t **out_ptrs;      /* num_out_ch entries */
    std::vector<float *> in_ports_buf;
    std::vector<float *> out_ports_buf;
};

static int jack_process_cb(jack_nframes_t nframes, void *arg) {
    JackContext *ctx = (JackContext *)arg;
    int nc_in  = ctx->num_in_ch;
    int nc_out = ctx->num_out_ch;

    for (int i = 0; i < nc_in; i++)
        ctx->in_ports_buf[i] = (float *)jack_port_get_buffer(ctx->in_ports[i], nframes);
    for (int i = 0; i < nc_out; i++)
        ctx->out_ports_buf[i] = (float *)jack_port_get_buffer(ctx->out_ports[i], nframes);

    /* The scratch buffers hold the buffer size at init. If the server has
     * switched to a larger one since, work through it in pieces instead of
     * dropping the rest of every period. */
    for (jack_nframes_t off = 0; off < nframes; off += (jack_nframes_t)ctx->buffer_size) {
        jack_nframes_t n = std::min(nframes - off, (jack_nframes_t)ctx->buffer_size);

        for (int i = 0; i < nc_in; i++) {
            const float *src = ctx->in_ports_buf[i] + off;
            int32_t *dst = ctx->in_ptrs[i];
            for (jack_nframes_t j = 0; j < n; j++) dst[j] = sample_from_float(src[j]);
        }

        ctx->user_callback(nc_in > 0 ? (const int32_t * const *)ctx->in_ptrs : NULL,
                           nc_out > 0 ? ctx->out_ptrs : NULL, (int)n, ctx->user_data);

        for (int i = 0; i < nc_out; i++) {
            float *dst = ctx->out_ports_buf[i] + off;
            const int32_t *src = ctx->out_ptrs[i];
            for (jack_nframes_t j = 0; j < n; j++) dst[j] = (float)src[j] / 2147483648.0f;
        }
    }

    return 0;
}

/* The rate is part of the stream format, so a change needs a new stream.  Some
 * servers also call this with the unchanged rate when the client starts. */
static int jack_srate_cb(jack_nframes_t rate, void *arg) {
    AudioBackend *ab = (AudioBackend *)arg;
    if (ab->sample_rate != 0 && rate != ab->sample_rate) ATOMIC_STORE_INT(&ab->needs_restart, 1);
    return 0;
}

static void jack_shutdown_cb(void *arg) {
    fprintf(stderr, "JACK: server shutdown\n");
    ATOMIC_STORE_INT(&((AudioBackend *)arg)->needs_restart, 1);
}

static int jack_init(AudioBackend *ab, const char *device_name,
                     unsigned int sample_rate, int num_in_ch, int num_out_ch,
                     const int *in_channel_map, const int *out_channel_map,
                     int buffer_size, audio_callback_t cb, void *userdata) {
    (void)sample_rate;
    (void)buffer_size;

    {
        static int warned = 0;
        if (!warned) {
            fprintf(stderr, "JACK: --sample-rate and --buffer are ignored (JACK server controls these)\n");
            warned = 1;
        }
    }

    JackContext *ctx = new (std::nothrow) JackContext();
    if (!ctx) return -1;
    ab->ctx = ctx;

    ctx->client        = NULL;
    ctx->num_in_ch     = num_in_ch;
    ctx->num_out_ch    = num_out_ch;
    ctx->in_map.resize(num_in_ch > 0 ? num_in_ch : 0);
    ctx->out_map.resize(num_out_ch > 0 ? num_out_ch : 0);
    for (int i = 0; i < num_in_ch; i++)
        ctx->in_map[i] = in_channel_map ? in_channel_map[i] : i;
    for (int i = 0; i < num_out_ch; i++)
        ctx->out_map[i] = out_channel_map ? out_channel_map[i] : i;
    ctx->user_callback = cb;
    ctx->user_data     = userdata;
    ctx->auto_connect  = true;
    ctx->active        = false;
    ctx->in_scratch    = NULL;
    ctx->out_scratch   = NULL;
    ctx->in_ptrs       = NULL;
    ctx->out_ptrs      = NULL;

    const char *client_name = (ab->client_name && ab->client_name[0]) ? ab->client_name
                              : (device_name && device_name[0])         ? device_name
                                                                        : "ulllas";
    jack_status_t status;
    /* Exact name: never let JACK silently append -01/-02.  A saved patchbay
     * is keyed by client/port name, so a collision must be an explicit error
     * with a clear hint instead of a silent rename.  Brief retries cover a
     * previous instance that JACK has not reaped yet during a fast restart. */
    ctx->client = NULL;
    for (int attempt = 0; attempt < 20 && !ctx->client; attempt++) {
        memset(&status, 0, sizeof(status));
        ctx->client = jack_client_open(client_name, JackUseExactName, &status, NULL);
        if (!ctx->client && (status & JackNameNotUnique)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        } else if (!ctx->client) {
            break;
        }
    }
    if (!ctx->client) {
        if (status & JackNameNotUnique) {
            fprintf(stderr,
                    "JACK: client name '%s' is already in use. "
                    "Choose a unique stable name with --jack-name (for example "
                    "--jack-name ulllas-rx1).\n",
                    client_name);
        } else {
            fprintf(stderr, "JACK: Failed to open client '%s' (status 0x%x)\n", client_name,
                    (unsigned)status);
        }
        delete ctx; ab->ctx = NULL;
        return -1;
    }
    fprintf(stderr, "JACK: client '%s' opened\n", jack_get_client_name(ctx->client));

    ctx->buffer_size = (int)jack_get_buffer_size(ctx->client);

    jack_set_process_callback(ctx->client, jack_process_cb, ctx);
    jack_set_sample_rate_callback(ctx->client, jack_srate_cb, ab);
    jack_on_shutdown(ctx->client, jack_shutdown_cb, ab);

    char port_name[64];
    for (int i = 0; i < num_in_ch; i++) {
        snprintf(port_name, sizeof(port_name), "input_%d", i);
        jack_port_t *p = jack_port_register(ctx->client, port_name,
                                             JACK_DEFAULT_AUDIO_TYPE,
                                             JackPortIsInput, 0);
        if (!p) {
            fprintf(stderr, "JACK: Failed to register input port %s\n", port_name);
            jack_client_close(ctx->client);
            delete ctx; ab->ctx = NULL;
            return -1;
        }
        ctx->in_ports.push_back(p);
    }

    for (int i = 0; i < num_out_ch; i++) {
        snprintf(port_name, sizeof(port_name), "output_%d", i);
        jack_port_t *p = jack_port_register(ctx->client, port_name,
                                             JACK_DEFAULT_AUDIO_TYPE,
                                             JackPortIsOutput, 0);
        if (!p) {
            fprintf(stderr, "JACK: Failed to register output port %s\n", port_name);
            jack_client_close(ctx->client);
            delete ctx; ab->ctx = NULL;
            return -1;
        }
        ctx->out_ports.push_back(p);
    }

    ab->num_input_channels  = num_in_ch;
    ab->num_output_channels = num_out_ch;
    ab->buffer_size         = ctx->buffer_size;
    ab->sample_rate         = (unsigned int)jack_get_sample_rate(ctx->client);

    /* Pre-allocate scratch buffers. Nothing in jack_process_cb may
     * allocate after this point. */
    if (num_in_ch > 0) {
        ctx->in_scratch = (int32_t *)calloc((size_t)num_in_ch * (size_t)ctx->buffer_size, sizeof(int32_t));
        ctx->in_ptrs    = (int32_t **)calloc((size_t)num_in_ch, sizeof(int32_t *));
        if (!ctx->in_scratch || !ctx->in_ptrs) {
            jack_client_close(ctx->client);
            free(ctx->in_scratch);
            free(ctx->in_ptrs);
            delete ctx;
            ab->ctx = NULL;
            return -1;
        }
    }
    if (num_out_ch > 0) {
        ctx->out_scratch = (int32_t *)calloc((size_t)num_out_ch * (size_t)ctx->buffer_size, sizeof(int32_t));
        ctx->out_ptrs    = (int32_t **)calloc((size_t)num_out_ch, sizeof(int32_t *));
        if (!ctx->out_scratch || !ctx->out_ptrs) {
            jack_client_close(ctx->client);
            free(ctx->in_scratch);
            free(ctx->in_ptrs);
            free(ctx->out_scratch);
            free(ctx->out_ptrs);
            delete ctx;
            ab->ctx = NULL;
            return -1;
        }
    }
    for (int i = 0; i < num_in_ch; i++)
        ctx->in_ptrs[i] = ctx->in_scratch + (size_t)i * (size_t)ctx->buffer_size;
    for (int i = 0; i < num_out_ch; i++)
        ctx->out_ptrs[i] = ctx->out_scratch + (size_t)i * (size_t)ctx->buffer_size;
    ctx->in_ports_buf.resize((size_t)(num_in_ch > 0 ? num_in_ch : 0));
    ctx->out_ports_buf.resize((size_t)(num_out_ch > 0 ? num_out_ch : 0));

    return 0;
}

static int jack_start(AudioBackend *ab) {
    JackContext *ctx = (JackContext *)ab->ctx;
    if (!ctx) return -1;

    if (jack_activate(ctx->client) != 0) {
        fprintf(stderr, "JACK: Failed to activate client\n");
        return -1;
    }
    ctx->active = true;
    ab->is_active = 1;

    if (ctx->auto_connect) {
        if (ctx->num_in_ch > 0) {
            const char **ports = jack_get_ports(ctx->client, NULL, NULL,
                                                 JackPortIsPhysical | JackPortIsOutput);
            if (ports) {
                int pcount = 0;
                while (ports[pcount]) pcount++;
                for (int i = 0; i < ctx->num_in_ch; i++) {
                    int physical = ctx->in_map[i];
                    if (physical < 0 || physical >= pcount) {
                        fprintf(stderr, "JACK: input channel %d is not available (have %d physical ports)\n",
                                physical, pcount);
                        continue;
                    }
                    if (jack_connect(ctx->client, ports[physical],
                                     jack_port_name(ctx->in_ports[i])) != 0) {
                        fprintf(stderr, "JACK: Failed to auto-connect input %d\n", i);
                    }
                }
                jack_free(ports);
            }
        }
        if (ctx->num_out_ch > 0) {
            const char **ports = jack_get_ports(ctx->client, NULL, NULL,
                                                 JackPortIsPhysical | JackPortIsInput);
            if (ports) {
                int pcount = 0;
                while (ports[pcount]) pcount++;
                for (int i = 0; i < ctx->num_out_ch; i++) {
                    int physical = ctx->out_map[i];
                    if (physical < 0 || physical >= pcount) {
                        fprintf(stderr, "JACK: output channel %d is not available (have %d physical ports)\n",
                                physical, pcount);
                        continue;
                    }
                    if (jack_connect(ctx->client,
                                     jack_port_name(ctx->out_ports[i]),
                                     ports[physical]) != 0) {
                        fprintf(stderr, "JACK: Failed to auto-connect output %d\n", i);
                    }
                }
                jack_free(ports);
            }
        }
    }

    return 0;
}

static int jack_stop(AudioBackend *ab) {
    JackContext *ctx = (JackContext *)ab->ctx;
    if (!ctx) return -1;
    jack_deactivate(ctx->client);
    ctx->active = false;
    ab->is_active = 0;
    return 0;
}

static void jack_destroy(AudioBackend *ab) {
    JackContext *ctx = (JackContext *)ab->ctx;
    if (!ctx) return;
    if (ctx->active) jack_deactivate(ctx->client);
    if (ctx->client) jack_client_close(ctx->client);
    free(ctx->in_scratch);
    free(ctx->out_scratch);
    free(ctx->in_ptrs);
    free(ctx->out_ptrs);
    delete ctx;
    ab->ctx = NULL;
}

static int jack_list_devices(AudioBackend *ab) {
    (void)ab;
    printf("JACK: Use system:capture_* and system:playback_* ports.\n");
    printf("     Run 'jack_lsp' to see available ports.\n");
    return 0;
}

static AudioBackendVtable jack_vtable = {
    jack_init,
    jack_start,
    jack_stop,
    jack_destroy,
    jack_list_devices
};

extern "C" AudioBackend *jack_backend_create(void) {
    AudioBackend *ab = (AudioBackend *)calloc(1, sizeof(AudioBackend));
    if (!ab) return NULL;
    ab->vtable = &jack_vtable;
    ab->ctx    = NULL;
    return ab;
}

#else

extern "C" AudioBackend *jack_backend_create(void) {
    fprintf(stderr, "JACK support not compiled in (install libjack-dev)\n");
    return NULL;
}

#endif
