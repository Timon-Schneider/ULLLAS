#ifndef ULLLAS_RECEIVER_H
#define ULLLAS_RECEIVER_H

/* The receiving side as a whole: network thread -> jitter buffer -> audio
 * callback, which adapts the playback speed if drift compensation is on.
 *
 * run_receiver() (stream.h) puts it between a real socket and a real device;
 * tests/stream_tests.c calls rx_stream_packet() and receiver_callback() itself. */

#include "drift_ctl.h"
#include "drift_src.h"
#include "jitter_buf.h"
#include "rate_est.h"
#include "rx_stream.h"

#ifdef ULLLAS_TEST_BACKEND
#include "test_report.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int channels, sample_rate, buffer_size;
    int drift_comp;

    JitterBuf jb;
    RxStream  net;

    /* Audio callback. */
    DriftCtl      drift;
    DriftSrc      src;
    int32_t      *src_buf; /* what goes from the jitter buffer to the converter */
    size_t        src_buf_frames;
    RateEstimator clock;    /* of the audio device */
    uint64_t      played;   /* frames requested by the device so far */
    ClockFix      tx_clock; /* the sender's, see tx_clock_read() */
    int           underruns;
    uint64_t      src_starved;

#ifdef ULLLAS_TEST_BACKEND
    Telemetry telemetry;
#endif
} Receiver;

/* Everything except the device and the socket.  Returns 0 on success; call
 * receiver_destroy() in any case. */
int  receiver_init(Receiver *r, const Config *cfg, int sample_rate, int buffer_size);
void receiver_destroy(Receiver *r);

/* audio_callback_t; userdata is the Receiver. */
int receiver_callback(const int32_t *const *inputs, int32_t *const *outputs, int nframes, void *userdata);

#ifdef __cplusplus
}
#endif

#endif
