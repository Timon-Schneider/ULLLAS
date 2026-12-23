#ifndef ULLLAS_STREAM_H
#define ULLLAS_STREAM_H

#include "config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Set up a stream and run it until the user quits (returns 0), it cannot be
 * started (-1), or the audio device or network went away or asked for a reset
 * and everything has to be set up again (RUN_RESTART). */
#define RUN_RESTART 1

int run_sender(const Config *cfg);
int run_receiver(const Config *cfg);

#ifdef __cplusplus
}
#endif

#endif
