#include "fec.h"
#include <stdlib.h>
#include <string.h>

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

/* The accumulator must be zeroed before the next group. We reset it
 * eagerly inside fec_tx_on_data after the caller has consumed the
 * parity payload via fec_tx_parity_buf. The caller signals consumption
 * by calling this helper. */
static void fec_tx_reset_after_emit(FecTxState *st) {
    memset(st->xor_buf, 0, st->payload_size);
}

/* ---------- receiver ---------- */

static int fec_rx_alloc(FecRxState *st, int group_size, size_t slot_stride, int dynamic) {
    memset(st, 0, sizeof(*st));
    if (group_size < 2 || group_size > FEC_MAX_GROUP) return -1;
    if (slot_stride == 0) return -1;

    st->group_size      = group_size;
    st->window_size     = group_size + 1;
    st->payload_size    = dynamic ? 0 : slot_stride;
    st->slot_stride     = slot_stride;
    st->dynamic_payload = dynamic;
    st->payloads        = (uint8_t *)calloc((size_t)st->window_size, slot_stride);
    st->slot_kind       = (uint8_t *)calloc((size_t)st->window_size, 1);
    st->slot_samples    = (uint16_t *)calloc((size_t)st->window_size, sizeof(uint16_t));
    st->slot_timestamps = (uint64_t *)calloc((size_t)st->window_size, sizeof(uint64_t));
    st->slot_timestamp_valid = (uint8_t *)calloc((size_t)st->window_size, 1);
    if (!st->payloads || !st->slot_kind || !st->slot_samples || !st->slot_timestamps ||
        !st->slot_timestamp_valid) {
        fec_rx_destroy(st);
        return -1;
    }
    st->enabled      = 1;
    st->head_seq     = 0;
    st->head_idx     = 0;
    st->head_off     = 0;
    st->started      = 0;
    st->max_seq_seen = 0;
    st->have_max_seq = 0;
    return 0;
}

int fec_rx_init(FecRxState *st, int group_size, size_t payload_size) {
    return fec_rx_alloc(st, group_size, payload_size, 0);
}

int fec_rx_init_dynamic(FecRxState *st, int group_size, size_t max_payload_size) {
    return fec_rx_alloc(st, group_size, max_payload_size, 1);
}

void fec_rx_destroy(FecRxState *st) {
    if (!st) return;
    free(st->payloads);
    free(st->slot_kind);
    free(st->slot_samples);
    free(st->slot_timestamps);
    free(st->slot_timestamp_valid);
    st->payloads     = NULL;
    st->slot_kind    = NULL;
    st->slot_samples = NULL;
    st->slot_timestamps = NULL;
    st->slot_timestamp_valid = NULL;
    st->enabled      = 0;
}

void fec_rx_reset(FecRxState *st) {
    if (!st->enabled) return;
    memset(st->slot_kind, 0, (size_t)st->window_size);
    memset(st->slot_timestamp_valid, 0, (size_t)st->window_size);
    st->head_seq     = 0;
    st->head_idx     = 0;
    st->head_off     = 0;
    st->started      = 0;
    st->max_seq_seen = 0;
    st->have_max_seq = 0;
}

static inline int slot_index(const FecRxState *st, int offset_from_head) {
    int idx = st->head_idx + offset_from_head;
    while (idx >= st->window_size) idx -= st->window_size;
    return idx;
}

/* Flush slot at head_idx if data; advance head. */
static void emit_head_slot(FecRxState *st, FecRxEmitCb emit, void *ud) {
    int       idx  = st->head_idx;
    uint8_t   kind = st->slot_kind[idx];
    uint32_t  seq  = st->head_seq;
    uint16_t  ns   = st->slot_samples[idx];
    uint8_t  *pl   = st->payloads + (size_t)idx * st->slot_stride;
    int       have_ts = st->slot_timestamp_valid[idx] != 0;
    uint64_t  ts      = st->slot_timestamps[idx];

    /* The last slot of each group is the parity position, not an audio
     * packet.  Track the position within the group directly instead of
     * using `seq % window_size`: the 32-bit sequence wrap is not aligned
     * to the window for most group sizes, which used to misclassify the
     * parity slot after UINT32_MAX. */
    int parity_pos = (st->head_off == st->group_size);

    if (kind == 1 || kind == 3) {
        /* kind 3 = reconstructed from parity.  Propagate that to callers so
         * receiver statistics can distinguish recovery from a normal packet. */
        emit(seq, ns, pl, kind == 3, ts, have_ts, ud);
    } else if (kind == 0 && !parity_pos) {
        st->unrecoverable_count++;
        emit(seq, st->expected_num_samples, NULL, 0, ts, have_ts, ud);
    }
    /* parity slot (present or missing): nothing to emit */

    st->slot_kind[idx] = 0;
    st->slot_timestamp_valid[idx] = 0;
    st->head_idx       = (st->head_idx + 1) % st->window_size;
    st->head_off       = (st->head_off + 1) % st->window_size;
    st->head_seq++;
}

static void derive_slot_timestamp(FecRxState *st, int target_off) {
    int target_slot = slot_index(st, target_off);
    if (st->slot_timestamp_valid[target_slot]) return;
    if (st->expected_num_samples == 0) return;
    for (int i = 0; i < st->group_size; i++) {
        if (i == target_off) continue;
        int s = slot_index(st, i);
        if (!st->slot_timestamp_valid[s]) continue;
        int64_t delta = (int64_t)(target_off - i) * (int64_t)st->expected_num_samples;
        int64_t ts = (int64_t)st->slot_timestamps[s] + delta;
        if (ts < 0) ts = 0;
        st->slot_timestamps[target_slot] = (uint64_t)ts;
        st->slot_timestamp_valid[target_slot] = 1;
        return;
    }
}

static void try_recover_group(FecRxState *st) {
    /* The window holds N+1 slots: positions 0..N-1 are data, position N
     * is parity. If the parity slot is populated and exactly one data
     * slot is empty, recover it via XOR of all received data + parity. */
    if (st->payload_size == 0) return;
    int parity_idx_off = st->group_size;
    int parity_slot    = slot_index(st, parity_idx_off);
    if (st->slot_kind[parity_slot] != 2) return;

    int missing_off = -1;
    int missing_count = 0;
    for (int i = 0; i < st->group_size; i++) {
        int s = slot_index(st, i);
        if (st->slot_kind[s] == 0) {
            missing_off = i;
            missing_count++;
        }
    }
    if (missing_count != 1) return;

    /* XOR all received data payloads with the parity payload into the
     * missing slot's storage. */
    int      target_idx  = slot_index(st, missing_off);
    uint8_t *target      = st->payloads + (size_t)target_idx * st->slot_stride;
    uint8_t *parity      = st->payloads + (size_t)parity_slot * st->slot_stride;
    memcpy(target, parity, st->payload_size);
    for (int i = 0; i < st->group_size; i++) {
        if (i == missing_off) continue;
        int            s   = slot_index(st, i);
        const uint8_t *src = st->payloads + (size_t)s * st->slot_stride;
        for (size_t b = 0; b < st->payload_size; b++) target[b] ^= src[b];
    }
    st->slot_kind[target_idx]    = 3;
    st->slot_samples[target_idx] = st->expected_num_samples;
    derive_slot_timestamp(st, missing_off);
    st->recovered_count++;
}

void fec_rx_process(FecRxState *st, uint32_t seq, int is_parity, uint16_t num_samples, uint64_t timestamp,
                    int have_timestamp, const uint8_t *payload, size_t payload_len, FecRxEmitCb emit,
                    void *ud) {
    if (!st->enabled) return;

    if (payload) {
        if (st->payload_size == 0) {
            if (!st->dynamic_payload || payload_len == 0 || payload_len > st->slot_stride) return;
            st->payload_size = payload_len;
        } else if (st->dynamic_payload) {
            if (payload_len != st->payload_size) return;
        } else {
            /* A short payload cannot fill this slot.  Dropping it makes the
             * slot count as lost, which is both safe and recoverable by FEC. */
            if (payload_len < st->payload_size) return;
        }
    }

    if (!st->have_max_seq || seq > st->max_seq_seen) {
        st->max_seq_seen = seq;
        st->have_max_seq = 1;
    }

    if (num_samples > 0) {
        if (st->expected_num_samples == 0) {
            st->expected_num_samples = num_samples;
        } else if (st->dynamic_payload && num_samples != st->expected_num_samples) {
            /* FEC sender requires uniform packet sizes; malformed or mixed
             * streams are dropped rather than corrupting the group. */
            return;
        }
    }

    if (!st->started) {
        /* Establish head_seq at the start of the group containing this
         * packet so window alignment is well-defined.  If the first packet
         * is a parity packet its position is known directly, independent of
         * any sequence-wrap modulo alignment. */
        uint32_t group_first = is_parity
                                   ? (uint32_t)(seq - (uint32_t)st->group_size)
                                   : (seq - (seq % (uint32_t)st->window_size));
        st->head_seq         = group_first;
        st->head_idx         = 0;
        st->head_off         = 0;
        memset(st->slot_kind, 0, (size_t)st->window_size);
        st->started = 1;
    }

    /* Use signed 32-bit distances for sequence arithmetic.  A plain
     * `seq >= head + window` check wraps when the sequence is near UINT32_MAX
     * and makes the advance loop run forever (libFuzzer found this). */
    int32_t sdiff = (int32_t)(seq - st->head_seq);

    /* Sender restart / large backwards jump: drop everything and re-arm. */
    if (sdiff < -(int32_t)(st->window_size * 4)) {
        fec_rx_flush(st, emit, ud);
        fec_rx_reset(st);
        uint32_t group_first = is_parity
                                   ? (uint32_t)(seq - (uint32_t)st->group_size)
                                   : (seq - (seq % (uint32_t)st->window_size));
        st->head_seq         = group_first;
        st->head_idx         = 0;
        st->head_off         = 0;
        st->started          = 1;
        sdiff                = (int32_t)(seq - st->head_seq);
    }

    /* If incoming seq is older than head, it's a late duplicate - drop. */
    if (sdiff < 0) return;

    /* A huge forward jump would otherwise make the loop below advance the
     * window billions of times.  Flush what we have and re-arm instead. */
    if (sdiff > (int32_t)(st->window_size * 4096)) {
        fec_rx_flush(st, emit, ud);
        fec_rx_reset(st);
        uint32_t group_first = is_parity
                                   ? (uint32_t)(seq - (uint32_t)st->group_size)
                                   : (seq - (seq % (uint32_t)st->window_size));
        st->head_seq         = group_first;
        st->head_idx         = 0;
        st->head_off         = 0;
        st->started          = 1;
        sdiff                = (int32_t)(seq - st->head_seq);
    }

    /* Advance window until the seq fits. Each advance may finalize an
     * older group (attempt recovery, then emit). */
    while ((int32_t)(seq - st->head_seq) >= (int32_t)st->window_size) {
        try_recover_group(st);
        for (int i = 0; i < st->window_size; i++) emit_head_slot(st, emit, ud);
    }

    int offset = (int)(seq - st->head_seq);
    int idx    = slot_index(st, offset);
    if (st->slot_kind[idx] != 0) {
        /* Duplicate (same seq seen twice). Ignore the second copy. */
        return;
    }
    if (payload) {
        if (st->payload_size == 0 || st->payload_size > st->slot_stride) return;
        memcpy(st->payloads + (size_t)idx * st->slot_stride, payload, st->payload_size);
    }
    st->slot_samples[idx] = num_samples;
    st->slot_timestamps[idx] = timestamp;
    st->slot_timestamp_valid[idx] = have_timestamp ? 1 : 0;
    st->slot_kind[idx]    = is_parity ? 2 : 1;

    /* Do not flush merely because the parity packet arrived.  On a jittery
     * network the parity can overtake the last data packet; flushing then
     * would turn that harmless reorder into an unrecoverable loss.  Recover
     * if possible, and emit only when every data slot in the group is
     * present.  A packet from the next group (the while loop above) still
     * bounds how long we wait. */
    if (st->slot_kind[slot_index(st, st->group_size)] == 2) {
        try_recover_group(st);
    }
    int complete = 1;
    for (int i = 0; i < st->group_size; i++) {
        if (st->slot_kind[slot_index(st, i)] == 0) {
            complete = 0;
            break;
        }
    }
    if (complete) {
        for (int i = 0; i < st->window_size; i++) emit_head_slot(st, emit, ud);
    }
}

void fec_rx_flush(FecRxState *st, FecRxEmitCb emit, void *ud) {
    if (!st->enabled) return;
    try_recover_group(st);
    for (int i = 0; i < st->window_size; i++) {
        /* On a normal shutdown the sender may stop in the middle of a
         * group.  Emit only slots up to the highest sequence actually seen;
         * the remaining slots were never sent and must not be counted as
         * lost audio. */
        if (st->have_max_seq && (int32_t)(st->head_seq - st->max_seq_seen) > 0) break;
        emit_head_slot(st, emit, ud);
    }
}

/* Expose to translation unit only - used by fec_tx_on_data when a parity
 * was returned to the caller. Keep it static, the public API will call
 * it from the inline `emitted` path. */
static void fec_tx_clear_after_emit_(FecTxState *st) {
    fec_tx_reset_after_emit(st);
}

/* The header advertised fec_tx_reset_after_emit indirectly. The
 * canonical contract: after the caller sends the parity, they must call
 * fec_tx_clear_after_emit which the udp_tx module wraps. */
void fec_tx_clear_after_emit(FecTxState *st) {
    fec_tx_clear_after_emit_(st);
}
