/*
 * Helpers.c - table maths and the control table.
 *
 * Plain C, no Arduino headers, no hardware access. Everything here is pure
 * computation over the three tables and the control array, which is what makes
 * it the part of the firmware that can be reasoned about without a board.
 */

#include <string.h>

#include "Helpers.h"

/* ============================================================== storage == */

uint16_t XDAC[TABLE_LEN];
uint16_t HSIO[TABLE_LEN];
uint16_t YDAC[YDAC_LEN];

volatile uint8_t Tables_Dirty = 0u;

ControlRow ControlTable[CTRL_COUNT];

volatile uint8_t CurrentControl = NO_CONTROL;

volatile uint8_t Selected_Trace = 0u;

/* ============================================================ HSIO edits ==
 *
 * The only two operations the HSIO table supports. Setting a pin drops it from
 * the clear mask and vice versa, so the last edit to a given index wins and an
 * index can never both set and clear the same pin.
 */

static void hsio_set_bit(uint16_t index, uint16_t bit)
{
    if (index >= TABLE_LEN) {
        return;
    }
    HSIO[index] |=  (uint16_t)((bit & HSIO_PIN_MASK) << HSIO_SET_SHIFT);
    HSIO[index] &= (uint16_t)~((bit & HSIO_PIN_MASK) << HSIO_CLR_SHIFT);
}

static void hsio_clear_bit(uint16_t index, uint16_t bit)
{
    if (index >= TABLE_LEN) {
        return;
    }
    HSIO[index] |=  (uint16_t)((bit & HSIO_PIN_MASK) << HSIO_CLR_SHIFT);
    HSIO[index] &= (uint16_t)~((bit & HSIO_PIN_MASK) << HSIO_SET_SHIFT);
}

/* ================================================================ tables ==*/

void Tables_Init(void)
{
    memset(XDAC, 0, sizeof XDAC);
    memset(HSIO, 0, sizeof HSIO);
    memset(YDAC, 0, sizeof YDAC);
    Tables_Dirty = 1u;
}

void Change_X_Sweep(uint16_t endpoint)
{
    uint16_t i;

    /*
     * Divide by 255, not 256, so the last point lands exactly on endpoint
     * rather than one step short of it. The product needs 32 bits: a 12-bit
     * endpoint times 255 is 20 bits, well past what uint16_t would hold.
     */
    for (i = 0u; i < SWEEP_POINTS; i++) {
        XDAC[i] = (uint16_t)(((uint32_t)i * (uint32_t)endpoint) / 255u);
    }

    /* Retrace parks at zero. Forced every call, per spec, so no earlier
     * endpoint can be left stranded in the retrace window. */
    for (i = RETRACE_START; i < TABLE_LEN; i++) {
        XDAC[i] = 0u;
    }
}

void Change_Y_Sweep(uint16_t endpoint)
{
    uint8_t i;

    /*
     * Divide by one less than the step count, for the same reason the X sweep
     * divides by 255: YDAC[0] == 0 and the last step lands exactly on endpoint.
     *
     * Not a fixed seven. The sweep only visits YDAC_STEPS entries, so with six
     * steps a divide by seven would put the endpoint at an index that is never
     * displayed and squeeze the whole picture into five sixths of the screen.
     */
    for (i = 0u; i < YDAC_STEPS; i++) {
        YDAC[i] = (uint16_t)(((uint32_t)i * (uint32_t)endpoint) / (YDAC_STEPS - 1u));
    }
}

/*
 * Both markers lay down the same shape - a two-beat pulse on the positive pin,
 * then a two-beat pulse on the negative pin three steps later - just on
 * different pins and at different places.
 */
static void apply_marker(uint16_t location, uint16_t posBit, uint16_t negBit)
{
    hsio_set_bit((uint16_t)(location + 0u), posBit);
    hsio_clear_bit((uint16_t)(location + 2u), posBit);

    hsio_set_bit((uint16_t)(location + 3u), negBit);
    hsio_clear_bit((uint16_t)(location + 5u), negBit);
}

/*
 * Blank the whole retrace, and unblank on the very last step so the beam is
 * live again by the time index 0 comes round.
 *
 * Written by both marker routines rather than one, so that zeroing HSIO and
 * calling either one still leaves the retrace blanked. The operations are
 * idempotent, so doing it twice costs nothing.
 */
static void apply_blanking(void)
{
    uint16_t i;

    for (i = RETRACE_START; i <= (TABLE_LEN - 2u); i++) {
        hsio_set_bit(i, HSIO_BLANKING);
    }
    hsio_clear_bit((uint16_t)(TABLE_LEN - 1u), HSIO_BLANKING);
}

void Change_X_Marker(uint16_t location)
{
    apply_marker(location, HSIO_MARKER1_POS, HSIO_MARKER1_NEG);
    apply_blanking();
}

void Change_X_Marker2(uint16_t location)
{
    apply_marker(location, HSIO_MARKER2_POS, HSIO_MARKER2_NEG);
    apply_blanking();
}

/* ============================================================== controls ==*/

void Control_Set_Lower(uint8_t id, uint16_t value)
{
    if (id < (uint8_t)CTRL_COUNT) {
        ControlTable[id].LowerBound = value;
    }
}

void Control_Set_Upper(uint8_t id, uint16_t value)
{
    if (id < (uint8_t)CTRL_COUNT) {
        ControlTable[id].UpperBound = value;
    }
}

/*
 * Does not raise the dirty flag. Dirty means "the user turned the knob", and
 * the main loop acts on it; a programmatic write raising it would make the
 * main loop chase its own tail.
 */
void Control_Set_Value(uint8_t id, uint16_t value)
{
    if (id < (uint8_t)CTRL_COUNT) {
        ControlTable[id].Value = value;
    }
}

uint16_t Control_Get_position(uint8_t id)
{
    if (id < (uint8_t)CTRL_COUNT) {
        return ControlTable[id].Value;
    }
    return 0u;
}

void Control_Set_Options(uint8_t id, uint8_t optionvalue)
{
    if (id < (uint8_t)CTRL_COUNT) {
        ControlTable[id].ControlOptions = optionvalue;
    }
}

void Control_Clean(uint8_t id)
{
    if (id < (uint8_t)CTRL_COUNT) {
        ControlTable[id].ControlDirty = CTRL_CLEAN;
    }
}

bool Control_Is_Dirty(uint8_t id)
{
    if (id < (uint8_t)CTRL_COUNT) {
        if (ControlTable[id].ControlDirty == CTRL_DIRTY) {
            ControlTable[id].ControlDirty = CTRL_CLEAN;
            return true;
        }
    }
    return false;
}

void SelectControl(uint8_t id)
{
    if ((id < (uint8_t)CTRL_COUNT) || (id == NO_CONTROL)) {
        CurrentControl = id;
    }
}

void Control_Step(int32_t delta)
{
    uint8_t     id = CurrentControl;
    ControlRow *row;
    int32_t     next;

    if ((id >= (uint8_t)CTRL_COUNT) || (delta == 0)) {
        return;                         /* parked, or nothing to do */
    }

    row  = &ControlTable[id];
    next = (int32_t)row->Value + delta;

    /*
     * Bounds in 32-bit signed, because with encoder acceleration delta can be
     * 25 at a time and a 16-bit intermediate would wrap straight past the
     * bound it was supposed to stop at.
     */
    if (delta > 0) {
        if (next > (int32_t)row->UpperBound) {
            next = (row->ControlOptions == (uint8_t)CTRL_OPTION_LIMIT)
                       ? (int32_t)row->UpperBound
                       : (int32_t)row->LowerBound;
        }
    } else {
        if (next < (int32_t)row->LowerBound) {
            next = (row->ControlOptions == (uint8_t)CTRL_OPTION_LIMIT)
                       ? (int32_t)row->LowerBound
                       : (int32_t)row->UpperBound;
        }
    }

    if ((uint16_t)next != row->Value) {
        row->Value        = (uint16_t)next;
        row->ControlDirty = CTRL_DIRTY;
    }
}
