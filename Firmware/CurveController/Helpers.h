#ifndef HELPERS_H
#define HELPERS_H
/*
 * Helpers.h - table maths and control-table accessors. Implemented in
 * Helpers.c, which is plain C and pulls in no Arduino headers.
 */

#include <stdint.h>
#include <stdbool.h>

#include "tables.h"
#include "controls.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- tables --*/

/* Zeroes XDAC, HSIO and YDAC. Call once, before the sweep engine starts. */
void Tables_Init(void);

/*
 * 256 points linearly spread from 0 to endpoint, so XDAC[0] == 0 and
 * XDAC[255] == endpoint. Integer maths throughout. Indices 256..271 are forced
 * back to zero on every call, so the retrace always parks the beam.
 */
void Change_X_Sweep(uint16_t endpoint);

/*
 * YDAC_STEPS evenly spaced values from 0 to endpoint: YDAC[0] == 0 and
 * YDAC[YDAC_STEPS - 1] == endpoint. Integer maths.
 */
void Change_Y_Sweep(uint16_t endpoint);

/*
 * Marker pulses on the two marker pins, plus the retrace blanking window.
 * Pure bit-set and bit-clear against the HSIO table; nothing else is touched.
 *
 * CAUTION: because it only ever adds set/clear actions, moving the marker does
 * not remove the old one. Zero the marker bits, or re-run Tables_Init() and
 * Change_X_Sweep(), before moving it. Written this way because the spec is
 * explicit that no other position may be altered.
 */
void Change_X_Marker(uint16_t location);

/* Marker 2. Same shape, different pins (HSIO bits 3 and 4), own location.
 * Both markers sit on the same Y step, the one Selected_Trace names. */
void Change_X_Marker2(uint16_t location);

/* --------------------------------------------------------------- controls -*/

void     Control_Set_Lower(uint8_t id, uint16_t value);
void     Control_Set_Upper(uint8_t id, uint16_t value);
void     Control_Set_Value(uint8_t id, uint16_t value);
uint16_t Control_Get_position(uint8_t id);
void     Control_Set_Options(uint8_t id, uint8_t optionvalue);
void     Control_Clean(uint8_t id);

/* True exactly once per change: consumes the flag on the way out. */
bool     Control_Is_Dirty(uint8_t id);

/* Parks or points the encoder. NO_CONTROL means "adjust nothing". */
void     SelectControl(uint8_t id);

/*
 * Applies an encoder movement to whichever row CurrentControl names, honouring
 * that row's bounds and its rollover/limit option, and marking it dirty if the
 * value actually moved. Does nothing while CurrentControl is NO_CONTROL.
 */
void     Control_Step(int32_t delta);

#ifdef __cplusplus
}
#endif

#endif /* HELPERS_H */
