#include "test_report.h"
#include "atomics.h"

#include <stdlib.h>
#include <string.h>

typedef unsigned long long ull;

/* Write one line to the file named by an environment variable, if it is set. */
static void write_line(const char *variable, const char *mode, const char *text) {
    const char *path = getenv(variable);
    if (!path || !*path) return;
    FILE *f = fopen(path, mode);
    if (!f) {
        if (*mode == 'w') fprintf(stderr, "test report: cannot write '%s'\n", path);
        return;
    }
    fputs(text, f);
    fputc('\n', f);
    fclose(f);
}

void test_mark_ready(void) {
    write_line("ULLLAS_TEST_READY", "w", "ready");
}

void test_report_sender(const Status *s, const TxReport *r, int final) {
    char json[512];
    if (!final) {
        snprintf(json, sizeof(json),
                 "{\"role\":\"sender\",\"t\":%.3f,\"frames_tx\":%llu,\"packets_tx\":%llu,"
                 "\"send_errors\":%llu,\"fec_parity_tx\":%llu}",
                 difftime(s->last, s->start), (ull)r->frames, (ull)r->packets, (ull)r->errors, (ull)r->parity);
        write_line("ULLLAS_TEST_STATS_JSONL", "a", json);
        return;
    }
    snprintf(json, sizeof(json),
             "{\"role\":\"sender\",\"channels\":%d,\"sample_rate\":%d,\"bit_depth\":%u,\"buffer\":%d,"
             "\"fec\":%u,\"frames_tx\":%llu,\"packets_tx\":%llu,\"send_errors\":%llu,"
             "\"fec_parity_tx\":%llu}",
             s->channels, s->sample_rate, s->cfg->bit_depth, s->buffer_size, s->cfg->fec_group_size, (ull)r->frames,
             (ull)r->packets, (ull)r->errors, (ull)r->parity);
    write_line("ULLLAS_TEST_STATS", "w", json);
}

void test_report_receiver(const Status *s, const RxReport *r, int final) {
    char json[768];
    ull  level_min = r->level_min == (size_t)-1 ? 0 : (ull)r->level_min;
    if (!final) {
        snprintf(json, sizeof(json),
                 "{\"role\":\"receiver\",\"t\":%.3f,\"packets_rx\":%llu,\"lost\":%llu,"
                 "\"recovered\":%llu,\"dups\":%llu,\"reorders\":%llu,\"underruns\":%d,"
                 "\"src_starved\":%llu,\"buf_disp\":%u,\"buf_min\":%llu,\"buf_max\":%llu}",
                 difftime(s->last, s->start), (ull)r->packets, (ull)r->lost, (ull)r->recovered, (ull)r->dups,
                 (ull)r->reorders, r->underruns, (ull)r->src_starved, (unsigned)(s->level + 0.5), level_min,
                 (ull)r->level_max);
        write_line("ULLLAS_TEST_STATS_JSONL", "a", json);
        return;
    }
    const Config *cfg = s->cfg;
    snprintf(json, sizeof(json),
             "{\"role\":\"receiver\",\"channels\":%d,\"sample_rate\":%d,\"bit_depth\":%u,\"buffer\":%d,"
             "\"jitter\":%u,\"plc\":%d,\"fec\":%u,\"drift_comp\":%d,\"packets_rx\":%llu,"
             "\"packets_lost\":%llu,\"dups\":%llu,\"reorders\":%llu,\"recovered\":%llu,"
             "\"underruns\":%d,\"src_starved\":%llu,\"frames_rx\":%llu,\"fec_data_rx\":%llu,"
             "\"fec_parity_rx\":%llu,\"buf_min\":%llu,\"buf_max\":%llu}",
             s->channels, s->sample_rate, cfg->bit_depth, s->buffer_size, cfg->jitter_packets, cfg->plc ? 1 : 0,
             cfg->fec_group_size, cfg->drift_comp ? 1 : 0, (ull)r->packets, (ull)r->lost, (ull)r->dups,
             (ull)r->reorders, (ull)r->recovered, r->underruns, (ull)r->src_starved, (ull)r->frames,
             (ull)r->fec_data, (ull)r->fec_parity, level_min, (ull)r->level_max);
    write_line("ULLLAS_TEST_STATS", "w", json);
}

#define TELEMETRY_ROWS 65536u /* far more than the callbacks between two writes */

int telemetry_open(Telemetry *t) {
    const char *path = getenv("ULLLAS_TEST_TELEMETRY");
    if (!path || !*path) return 0;
    t->rows = (TelemetryRow *)malloc(TELEMETRY_ROWS * sizeof(TelemetryRow));
    if (!t->rows) return -1;
    memset(t->rows, 0, TELEMETRY_ROWS * sizeof(TelemetryRow)); /* touch it now */
    t->file  = fopen(path, "w");
    t->start = test_backend_now_seconds();
    return 0;
}

void telemetry_add(Telemetry *t, TelemetryRow row) {
    if (t->file && t->in - ATOMIC_LOAD_ACQ(&t->out) < TELEMETRY_ROWS) {
        row.abs   = test_backend_now_seconds();
        row.t     = row.abs - t->start;
        row.frame = t->frames;
        t->rows[t->in % TELEMETRY_ROWS] = row;
        ATOMIC_STORE_REL(&t->in, t->in + 1u);
    }
    t->frames += (uint64_t)row.nframes;
}

void telemetry_write(Telemetry *t) {
    if (!t->file) return;
    uint64_t in = ATOMIC_LOAD_ACQ(&t->in), out = t->out;
    for (; out != in; out++) {
        const TelemetryRow *r = &t->rows[out % TELEMETRY_ROWS];
        fprintf(t->file,
                "{\"t\":%.6f,\"abs\":%.6f,\"frame\":%llu,\"nframes\":%d,\"avail\":%zu,\"fifo\":%zu,"
                "\"total\":%zu,\"target\":%d,\"started\":%d,\"drift\":%d,\"ratio\":%.9f,"
                "\"tx_rate\":%.9f,\"rx_rate\":%.9f,\"tx_unc\":%.3f,\"rx_unc\":%.3f,"
                "\"underruns\":%d,\"src_starved\":%llu,\"tx_burst\":%u,\"rx_burst\":%u,"
                "\"skipped\":%llu,\"since\":%.1f,\"written\":%llu}\n",
                r->t, r->abs, (ull)r->frame, r->nframes, r->avail, r->fifo, r->avail + r->fifo, r->target, r->started,
                r->drift, r->ratio, r->tx_rate, r->rx_rate, r->tx_unc, r->rx_unc, r->underruns, (ull)r->src_starved,
                r->tx_burst, r->rx_burst, (ull)r->skipped, r->since, (ull)r->written);
    }
    fflush(t->file);
    ATOMIC_STORE_REL(&t->out, out);
}

void telemetry_close(Telemetry *t) {
    telemetry_write(t);
    if (t->file) fclose(t->file);
    free(t->rows);
}
