#ifndef ULLLAS_STATUS_H
#define ULLLAS_STATUS_H

/* Everything the program tells the user while a stream is running.
 *
 * This only formats and prints on the main thread.  It knows nothing about how
 * the numbers come about: the sender and the receiver hand over a report. */

#include "config.h"

#include <stddef.h>
#include <stdint.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STATUS_INTERVAL_S 2

typedef struct {
    const Config *cfg;
    int           channels, sample_rate, buffer_size; /* what the device really uses */
    time_t        start, last;                        /* first and most recent report */
    double        level;                              /* receiver: displayed buffer level, smoothed */
    int           fec_noted;
    uint64_t      format_noted;
} Status;

typedef struct {
    uint64_t frames, packets, errors, parity;
    int32_t  peak;
} TxReport;

typedef struct {
    uint64_t frames, packets, lost, recovered, dups, reorders;
    uint64_t fec_data, fec_parity;
    int      underruns;
    uint64_t src_starved;
    double   ratio;
    size_t   level_min, level_max; /* since the last report; min (size_t)-1: no callback ran */
    int32_t  peak;
} RxReport;

/* Warns if the device does not use what was asked for. */
void status_init(Status *s, const Config *cfg, int channels, int sample_rate, int buffer_size);

/* Advice on the receiver's options. */
void status_receiver_advice(const Status *s);

/* The stream is up: print what it is and start the clock for the reports. */
void status_sender_ready(Status *s);
void status_receiver_ready(Status *s, int target_frames);

/* Is the next report due?  Resets the timer if so. */
int  status_due(Status *s);
void status_sender(Status *s, const TxReport *r);
void status_receiver(Status *s, const RxReport *r);

/* The sender's FEC group size + 1 / stream format if it differs from ours, else
 * 0 (see RxStream.fec_foreign and UdpReceiver.foreign_format).  Prints a note
 * whenever that changes. */
void status_foreign_stream(Status *s, int fec, uint64_t format);

/* Final counters; only the test build does something with them. */
void status_sender_final(const Status *s, const TxReport *r);
void status_receiver_final(const Status *s, const RxReport *r);

#ifdef __cplusplus
}
#endif

#endif
