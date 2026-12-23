#ifndef ULLLAS_TEST_REPORT_H
#define ULLLAS_TEST_REPORT_H

/* What the headless test build (ULLLAS_TEST_BACKEND) adds to the program: the
 * backend itself and machine-readable reports for the suite in tests/tools. */

#include "audio.h"
#include "status.h"

#include <stdint.h>
#include <stdio.h>

/* test_backend.c */
AudioBackend *test_backend_create(void);
int           test_backend_should_stop(void);
double        test_backend_now_seconds(void);
double        test_backend_rx_timestamp(double now);

/* The stream is up (ULLLAS_TEST_READY). */
void test_mark_ready(void);

/* Counters as JSON: periodic (ULLLAS_TEST_STATS_JSONL) or final (ULLLAS_TEST_STATS). */
void test_report_sender(const Status *s, const TxReport *r, int final);
void test_report_receiver(const Status *s, const RxReport *r, int final);

/* Buffer/pitch telemetry of every audio callback (ULLLAS_TEST_TELEMETRY): filled
 * by the callback, written to the file by the main thread. */
typedef struct {
    double   t, abs, ratio, tx_rate, rx_rate, tx_unc, rx_unc, since;
    uint64_t frame, src_starved, skipped;
    uint64_t written; /* sender frame counter at the end of the audio in the buffer */
    size_t   avail, fifo;
    int      nframes, target, started, drift, underruns;
    unsigned tx_burst, rx_burst;
} TelemetryRow;

typedef struct {
    FILE         *file;
    TelemetryRow *rows;
    uint64_t      in, out;
    double        start;
    uint64_t      frames; /* played so far */
} Telemetry;

int  telemetry_open(Telemetry *t); /* 0 = ok or not wanted */
void telemetry_add(Telemetry *t, TelemetryRow row); /* sets t, abs and frame */
void telemetry_write(Telemetry *t);
void telemetry_close(Telemetry *t);

#endif
