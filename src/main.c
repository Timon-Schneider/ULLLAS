/*
 * ULLLAS: ultra low latency audio streaming over a LAN.
 *
 *   sender.c      audio callback -> UDP packets (udp_tx.c)
 *   receiver.c    ties together the units of the receiving side:
 *     rx_stream.c   network thread: UDP packets (udp_rx.c) -> jitter buffer
 *     jitter_buf.c  how much audio is held back, and skipping what is too much
 *     drift_ctl.c   playback speed that follows the sender's clock
 *   status.c      everything printed while a stream is running
 *   platform.c    clock, waiting, Ctrl-C
 *
 * The main thread only starts a stream and prints its status.
 */

#include "audio.h"
#include "config.h"
#include "platform.h"
#include "stream.h"

#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv) {
    (void)mono_seconds(); /* latch the timer frequency while single-threaded */

    Config cfg;
    if (config_parse(&cfg, argc, argv) != 0) {
        return 1;
    }

    app_catch_signals();

    if (cfg.list_devices) {
        AudioBackend *ab = audio_backend_create(cfg.backend, cfg.client_name);
        if (ab) {
            ab->vtable->list_devices(ab);
            free(ab);
            return 0;
        }
        fprintf(stderr, "No backend available to list devices\n");
        return 1;
    }

    /* Rebuild the stream when the audio device or server asks for it or goes
     * away. Once a stream has been running, keep retrying: the driver may
     * take a while to come back. */
    int rc, recovering = 0;
    for (;;) {
        rc = cfg.is_sender ? run_sender(&cfg) : run_receiver(&cfg);
        if (rc == RUN_RESTART) recovering = 1;
        else if (rc == 0 || !recovering) break;
        fprintf(stderr, "Audio device or network was reset - reinitialising...\n");
        for (int i = 0; i < 10 && app_should_run(); i++) main_sleep_ms(100);
        if (!app_should_run()) {
            rc = 0;
            break;
        }
    }
    app_finished();
    return rc;
}
