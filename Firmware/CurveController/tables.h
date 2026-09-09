#ifndef TABLES_H
#define TABLES_H
/*
 * tables.h - the three DMA tables.
 *
 * XDAC and HSIO are 272 entries: 256 points of live sweep, then 16 points of
 * retrace in which the beam is blanked and the double buffer is swapped.
 * YDAC is 8 entries, one per vertical step, advanced once per sweep.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TABLE_LEN       272u    /* 256 + 16 */
#define SWEEP_POINTS    256u    /* live part, indices 0..255 */
#define RETRACE_START   256u    /* first retrace index */

/*
 * Number of vertical steps, and so the number of curves in one field. Six or
 * eight; hardcoded, because changing it changes the X sweep rate too (see
 * sweep_engine.h) and nothing in the instrument needs it to move at runtime.
 *
 * Six is the default: it is plenty on a scope screen, and it costs a third
 * less interrupt load than eight. Eight lines up with the graticule's eight
 * vertical divisions if that is worth more than the CPU.
 */
#define YDAC_STEPS      6u
#define YDAC_LEN        YDAC_STEPS

extern uint16_t XDAC[TABLE_LEN];
extern uint16_t HSIO[TABLE_LEN];
extern uint16_t YDAC[YDAC_LEN];

/*
 * ------------------------------------------------------------ HSIO format --
 *
 * An HSIO entry is not a level, it is a pair of masks: which pins this step
 * SETS and which it CLEARS. Pins named in neither are left alone.
 *
 *   bits 0..7   set mask
 *   bits 8..15  clear mask
 *
 * That encoding is what the spec asks for in three separate places and it is
 * the only one that satisfies all three at once:
 *
 *   "all pins need the change to the table value in one operation"
 *       -> one BSRR store, which takes a set half and a clear half
 *   "the table uses only bit-set and bit-clear instructions"
 *       -> a step that says nothing about a pin does nothing to it
 *   "logically OR-ed with the actual output register"
 *       -> untouched pins keep whatever the CPU last put there
 *
 * The third is load bearing for the fault path. When over-current asserts
 * BLANKING mid-sweep it has to stay asserted until index 271 clears it, and it
 * does, precisely because indices 0..255 never mention bit 2. Had the table
 * held levels instead, the very next DMA beat would have driven blanking back
 * low and the fault would have blinked instead of held.
 *
 * The shadow table the DMA actually reads holds finished BSRR words; the
 * conversion happens in the retrace window. See sweep_engine.cpp.
 */
#define HSIO_SET_SHIFT  0u
#define HSIO_CLR_SHIFT  8u
#define HSIO_PIN_MASK   0x1Fu   /* five pins */

/* Output bit assignments within the set/clear masks. */
#define HSIO_MARKER1_POS 0x01u  /* bit 0 */
#define HSIO_MARKER1_NEG 0x02u  /* bit 1 */
#define HSIO_BLANKING    0x04u  /* bit 2 */
#define HSIO_MARKER2_POS 0x08u  /* bit 3 */
#define HSIO_MARKER2_NEG 0x10u  /* bit 4 */

/* The four marker bits, as one mask. Gated per frame - see below. */
#define HSIO_MARKER_BITS 0x1Bu

/*
 * Raised by the caller after any of the Change_* routines, cleared by the sweep
 * engine once the shadow tables have been rebuilt. See sweep_engine.cpp.
 */
extern volatile uint8_t Tables_Dirty;

/*
 * One field of beats. The HSIO shadow the DMA reads is this long, not
 * TABLE_LEN, because the markers must appear on one Y step only and a
 * 272-entry table shared by every frame cannot express that. See
 * sweep_engine.cpp.
 */
#define FIELD_BEATS     (TABLE_LEN * YDAC_STEPS)

/*
 * Which Y step carries the markers, 0..YDAC_STEPS-1. The user picks the trace
 * they want to measure; the markers show where on it, and the ADC samples
 * there. Mirrored from CTRL_SELECTED_TRACE.
 */
extern volatile uint8_t Selected_Trace;

#ifdef __cplusplus
}
#endif

#endif /* TABLES_H */
