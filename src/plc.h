#ifndef ULLLAS_PLC_H
#define ULLLAS_PLC_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Packet loss concealment.  Lost audio is replaced so that the timeline stays
 * intact.  Without PLC (default) that is silence, with a click on both sides.
 *
 * With PLC the sound just goes on: the passage of the recent past that resembles
 * the last few milliseconds most is repeated (a pitch period of a voice, a few of
 * a chord), and the first packet after the gap is blended in from there.  Nothing
 * waits for anything, so it adds no latency.  A longer gap fades out.
 */

#define PLC_CHANNELS 16
#define PLC_HISTORY  8192 /* frames; holds the longest lag plus the longest gap */
#define PLC_ORDER    32

typedef struct {
    int channels;
    int enabled;

    /* What was played last, a ring of interleaved frames. */
    int32_t history[PLC_HISTORY * PLC_CHANNELS];
    int     history_pos, history_count;

    /* The current gap. */
    int          active;  /* from its first frame until the audio after it is blended in */
    unsigned int pos;     /* frames since its start */
    unsigned int hold;    /* frames before the fade-out starts */
    unsigned int fade;    /* length of the fade-out */
    unsigned int blended; /* frames of the audio after it, up to `blend` */
    int          source;  /* start of the repeated passage in the history */
    int          lag;     /* its length */
    double       gain[PLC_CHANNELS];
    /* The passage never fits exactly.  The difference is continued by linear
     * prediction, in which it dies away smoothly. */
    double coeff[PLC_CHANNELS][PLC_ORDER];
    double recent[PLC_CHANNELS][PLC_ORDER]; /* last predicted differences, a ring */

    unsigned int sample_rate, blend;
} PlcState;

void plc_init(PlcState *s, int channels, unsigned int sample_rate, int enabled);

/* A new stream begins: forget the old one. */
void plc_reset(PlcState *s);

/* Audio has arrived.  Right after a gap, its beginning is changed to follow on
 * from the concealment. */
void plc_observe_packet(PlcState *s, int32_t *interleaved, int num_frames);

/* Write `frames` interleaved frames to fill a gap (or its continuation).  None at
 * all is fine too: the next packet is still blended in. */
void plc_conceal(PlcState *s, size_t frames, int32_t *out_interleaved);

/* The output has been silent for a while: do not continue what came before. */
void plc_mute(PlcState *s);

#ifdef __cplusplus
}
#endif

#endif
