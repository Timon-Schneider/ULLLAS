#include "fec.h"
#include <stdlib.h>
#include <string.h>

enum { SLOT_EMPTY = 0, SLOT_DATA, SLOT_PARITY, SLOT_RECOVERED };

/* ---------- sender ---------- */

int fec_tx_init(FecTxState *st, int group_size, size_t payload_size) {
    memset(st, 0, sizeof(*st));
    if (group_size < 2 || group_size > FEC_MAX_GROUP) return -1;
    if (payload_size == 0) return -1;
    st->xor_buf = (uint8_t *)calloc(1, payload_size);
    if (!st->xor_buf) return -1;
    st->enabled            = 1;
    st->group_size         = group_size;
    st->payload_size       = payload_size;
    st->received_in_group  = 0;
    return 0;
}

void fec_tx_destroy(FecTxState *st) {
    if (!st) return;
    free(st->xor_buf);
    st->xor_buf = NULL;
    st->enabled = 0;
}

int fec_tx_on_data(FecTxState *st, const uint8_t *payload, size_t payload_len) {
    if (!st->enabled) return 0;
    if (payload_len > st->payload_size) payload_len = st->payload_size;

    /* XOR payload into accumulator. Trailing bytes (if payload is short)
     * left as their previous values - the XOR identity for "no
     * contribution" is zero. We rely on the size constraint enforced at
     * sender init so this normally never happens. */
    uint8_t       *acc = st->xor_buf;
    const uint8_t *src = payload;
    for (size_t i = 0; i < payload_len; i++) acc[i] ^= src[i];

    st->received_in_group++;
    if (st->received_in_group >= st->group_size) {
        st->received_in_group = 0;
        return 1; /* emit parity */
    }
    return 0;
}

const uint8_t *fec_tx_parity_buf(const FecTxState *st) {
    return st->xor_buf;
}

void fec_tx_clear_after_emit(FecTxState *st) {
    memset(st->xor_buf, 0, st->payload_size);
}

/* ---------- receiver ---------- */

int fec_rx_init(FecRxState *st, int group_size, size_t payload_size) {
    memset(st, 0, sizeof(*st));
    if (group_size < 2 || group_size > FEC_MAX_GROUP) return -1;
    if (payload_size == 0) return -1;

    st->group_size  = group_size;
    st->window_size = group_size + 1;
    st->payload_capacity = payload_size;
    st->payload_size     = payload_size;
    st->payloads     = (uint8_t *)calloc((size_t)st->window_size, payload_size);
    st->slot_kind    = (uint8_t *)calloc((size_t)st->window_size, 1);
    st->slot_samples = (uint16_t *)calloc((size_t)st->window_size, sizeof(uint16_t));
    if (!st->payloads || !st->slot_kind || !st->slot_samples) {
        fec_rx_destroy(st);
        return -1;
    }
    st->enabled = 1;
    return 0;
}

void fec_rx_destroy(FecRxState *st) {
    if (!st) return;
    free(st->payloads);
    free(st->slot_kind);
    free(st->slot_samples);
    st->payloads     = NULL;
    st->slot_kind    = NULL;
    st->slot_samples = NULL;
    st->enabled      = 0;
}

void fec_rx_reset(FecRxState *st) {
    if (!st->enabled) return;
    memset(st->slot_kind, 0, (size_t)st->window_size);
    st->head_seq     = 0;
    st->next_off     = 0;
    st->started      = 0;
    st->max_seq_seen = 0;
    st->have_max_seq = 0;
    st->expected_num_samples = 0;
}

int fec_rx_set_payload_size(FecRxState *st, size_t payload_size) {
    if (!st->enabled || payload_size == 0 || payload_size > st->payload_capacity) return -1;
    if (payload_size != st->payload_size) {
        fec_rx_reset(st);
        st->payload_size = payload_size;
    }
    return 0;
}

/* Align the window with the group containing `seq`. Nothing before this
 * packet is expected, so it can be emitted without waiting for it. */
static void arm_window(FecRxState *st, uint32_t seq, int is_parity) {
    uint32_t off = is_parity ? (uint32_t)st->group_size : seq % (uint32_t)st->window_size;
    memset(st->slot_kind, 0, (size_t)st->window_size);
    st->head_seq = seq - off;
    st->next_off = (int)off;
    st->started  = 1;
}

/* Hand data slot `next_off` to the caller; an empty slot counts as lost. */
static void emit_next(FecRxState *st, FecRxEmitCb emit, void *ud) {
    int      off  = st->next_off++;
    uint8_t  kind = st->slot_kind[off];
    uint32_t seq  = st->head_seq + (uint32_t)off;

    if (kind == SLOT_DATA || kind == SLOT_RECOVERED) {
        emit(seq, st->slot_samples[off], st->payloads + (size_t)off * st->payload_size, kind == SLOT_RECOVERED, ud);
    } else {
        st->unrecoverable_count++;
        emit(seq, st->expected_num_samples, NULL, 0, ud);
    }
}

static void next_group(FecRxState *st) {
    memset(st->slot_kind, 0, (size_t)st->window_size);
    st->head_seq += (uint32_t)st->window_size;
    st->next_off = 0;
}

/* If the parity packet is present and exactly one data slot is empty, rebuild
 * it as the XOR of parity and all other data slots. */
static void try_recover_group(FecRxState *st) {
    if (st->slot_kind[st->group_size] != SLOT_PARITY) return;

    int missing = -1;
    for (int i = 0; i < st->group_size; i++) {
        if (st->slot_kind[i] != SLOT_EMPTY) continue;
        if (missing >= 0) return;
        missing = i;
    }
    if (missing < 0) return;

    uint8_t *target = st->payloads + (size_t)missing * st->payload_size;
    memcpy(target, st->payloads + (size_t)st->group_size * st->payload_size, st->payload_size);
    for (int i = 0; i < st->group_size; i++) {
        if (i == missing) continue;
        const uint8_t *src = st->payloads + (size_t)i * st->payload_size;
        for (size_t b = 0; b < st->payload_size; b++) target[b] ^= src[b];
    }
    st->slot_kind[missing]    = SLOT_RECOVERED;
    st->slot_samples[missing] = st->expected_num_samples;
    st->recovered_count++;
}

void fec_rx_process(FecRxState *st, uint32_t seq, int is_parity, uint16_t num_samples, const uint8_t *payload,
                    size_t payload_len, FecRxEmitCb emit, void *ud) {
    if (!st->enabled) return;

    /* A short payload cannot fill this slot.  Dropping it makes the slot
     * count as lost, which is both safe and recoverable by FEC.  Without
     * this check the memcpy below would read past the caller's buffer for
     * malformed/truncated UDP packets. */
    if (!payload || payload_len < st->payload_size) return;

    /* Use signed 32-bit distances for sequence arithmetic.  A plain
     * `seq >= head + window` check wraps when the sequence is near UINT32_MAX
     * and makes the advance loop run forever (libFuzzer found this).
     * A sender restart (large backwards jump) or a huge forward jump, which
     * would advance the window millions of times, re-arms instead. */
    int32_t sdiff = st->started ? (int32_t)(seq - st->head_seq) : 0;
    if (sdiff < -(int32_t)(st->window_size * 4) || sdiff > (int32_t)(st->window_size * 4096)) {
        fec_rx_flush(st, emit, ud);
        fec_rx_reset(st);
        sdiff = 0;
    }
    /* Older than the window: a late duplicate. */
    if (sdiff < 0) return;

    if (!st->started) arm_window(st, seq, is_parity);
    if (!st->have_max_seq || (int32_t)(seq - st->max_seq_seen) > 0) {
        st->max_seq_seen = seq;
        st->have_max_seq = 1;
    }
    if (num_samples > 0) st->expected_num_samples = num_samples;

    /* A packet of a later group bounds how long we wait: finalize every older
     * group (attempt recovery, then emit the rest). */
    while ((int32_t)(seq - st->head_seq) >= (int32_t)st->window_size) {
        try_recover_group(st);
        while (st->next_off < st->group_size) emit_next(st, emit, ud);
        next_group(st);
    }

    int off = (int)(seq - st->head_seq);
    if (st->slot_kind[off] != SLOT_EMPTY) return; /* duplicate */
    memcpy(st->payloads + (size_t)off * st->payload_size, payload, st->payload_size);
    st->slot_samples[off] = num_samples;
    st->slot_kind[off]    = is_parity ? SLOT_PARITY : SLOT_DATA;

    /* Emit everything that is in order right away; audio only waits when a
     * packet in front of it is missing, and then only until it arrives late
     * or the parity packet can rebuild it. */
    try_recover_group(st);
    while (st->next_off < st->group_size && st->slot_kind[st->next_off] != SLOT_EMPTY) emit_next(st, emit, ud);
}

void fec_rx_flush(FecRxState *st, FecRxEmitCb emit, void *ud) {
    if (!st->enabled || !st->started) return;
    try_recover_group(st);
    /* On a normal shutdown the sender may stop in the middle of a group.
     * Emit only slots up to the highest sequence actually seen; the remaining
     * slots were never sent and must not be counted as lost audio. */
    while (st->next_off < st->group_size &&
           (int32_t)(st->head_seq + (uint32_t)st->next_off - st->max_seq_seen) <= 0) {
        emit_next(st, emit, ud);
    }
    next_group(st);
}
