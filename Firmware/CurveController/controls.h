#ifndef CONTROLS_H
#define CONTROLS_H
/*
 * controls.h - the control table the encoder drives.
 *
 * Ten rows, five columns. Each row is one user-adjustable quantity with its
 * own bounds, its own edge behaviour, and a dirty flag the main loop polls.
 */

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Row names.
 *
 * An enum rather than a pile of #defines. Both are compile-time constants and
 * generate identical code - the index folds into the addressing mode either
 * way - but the enum also gives the compiler CTRL_COUNT for free, so the table
 * and the name list cannot drift apart.
 */
typedef enum {
    CTRL_X_SWEEP_END = 0,   /* endpoint handed to Change_X_Sweep   */
    CTRL_Y_STEP_END,        /* endpoint handed to Change_Y_Sweep   */
    CTRL_X_MARKER1,         /* location handed to Change_X_Marker   */
    CTRL_X_MARKER2,         /* location handed to Change_X_Marker2  */
    CTRL_SELECTED_TRACE,    /* which Y step carries the markers    */
    CTRL_CURRENT_LIMIT,     /* trips OverCurrent_Handler           */
    CTRL_POWER_LIMIT,       /* trips OverPower_Handler             */
    CTRL_CHANNEL_MODE,      /* CHANNEL_A / CHANNEL_B / CHANNEL_ALT */
    CTRL_DISPLAY_MODE,
    CTRL_TRIGGER_LEVEL,
    CTRL_COUNT              /* == 10 */

    /* Step count and screen refresh are deliberately NOT here. Both are
     * compile-time in tables.h and sweep_engine.h, because the X sweep rate is
     * derived from them and nothing in the instrument changes them. */
} CtrlId;

/* Not a row. Parks the encoder so it adjusts nothing. */
#define NO_CONTROL      0xFFu

/* Fourth column. What happens when a step would leave the bounds. */
typedef enum {
    CTRL_OPTION_ROLLOVER = 0,   /* past the top -> lower bound, and back      */
    CTRL_OPTION_LIMIT    = 1    /* past the top -> stick at the bound         */
} CtrlOption;

/* Fifth column. Only these two values are ever stored. */
#define CTRL_CLEAN      0x00u
#define CTRL_DIRTY      0xFFu

/*
 * One row. Exactly eight bytes, which is deliberate: the compiler indexes it
 * with a shift instead of a multiply, and every column is then a constant
 * offset off that. A 2D array with a column enum compiles to the same thing
 * but gives up the type checking.
 */
typedef struct {
    uint16_t LowerBound;
    uint16_t UpperBound;
    uint16_t Value;
    uint8_t  ControlOptions;
    uint8_t  ControlDirty;
} ControlRow;

extern ControlRow ControlTable[CTRL_COUNT];

/*
 * Which row the encoder currently drives, or NO_CONTROL. Written by
 * SelectControl() and by the encoder button; read in the encoder ISR path.
 */
extern volatile uint8_t CurrentControl;

#ifdef __cplusplus
}
#endif

#endif /* CONTROLS_H */
