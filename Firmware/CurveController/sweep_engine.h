#ifndef SWEEP_ENGINE_H
#define SWEEP_ENGINE_H
/*
 * sweep_engine.h - the DMA-driven sweep: two DACs and the HSIO output block.
 */

#include <stdint.h>
#include <stdbool.h>

#include "tables.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ------------------------------------------------------------- timing -----
 *
 * The picture is built from the inside out:
 *
 *   272 beats            one X sweep                    a frame
 *   YDAC_STEPS frames    one pass down the YDAC table   a field
 *   2 fields             one complete picture
 *
 * The channel is chosen once per field, so in alternate mode a given curve is
 * only refreshed once per picture. That is why the PICTURE rate is the one
 * pinned at 50 or 60 Hz: pin the field rate instead and the alternating
 * channels flicker against each other.
 *
 *   frame rate = 2 * SCREEN_REFRESH_HZ * YDAC_STEPS
 *
 * Everything below is derived from those two numbers. Both are compile time:
 * neither moves at runtime, and the step count cannot, because changing it
 * changes the X sweep rate with it.
 *
 * 60 Hz and 6 steps is the default. Of the four sensible combinations it is
 * both the most accurate and the cheapest, and 60 Hz has more flicker margin
 * than 50 on a short-persistence phosphor:
 *
 *   refresh steps  frame  ticks     actual     error   beat kHz   ISR
 *        50     6    600   1042    599.808   -0.0320%     163.1  10.6%
 *        50     8    800    781    800.256   +0.0320%     217.7  14.1%
 *        60     6    720    868    720.046   +0.0064%     195.9  12.7%   <--
 *        60     8    960    651    960.061   +0.0064%     261.1  16.9%
 *
 * If the supply ripple ever turns out to be visible in the traces, note that
 * matching SCREEN_REFRESH_HZ to the local mains frequency makes the frame rate
 * an exact multiple of the ripple and holds the artefact still. That is the one
 * argument for 50 Hz here.
 */
#ifndef SCREEN_REFRESH_HZ
#define SCREEN_REFRESH_HZ   60ul
#endif

#define SWEEP_FIELD_HZ  (2ul * SCREEN_REFRESH_HZ)
#define SWEEP_FRAME_HZ  (SWEEP_FIELD_HZ * YDAC_STEPS)
#define SWEEP_BEAT_HZ   (SWEEP_FRAME_HZ * TABLE_LEN)

/*
 * Brings up TIM6, TIM7, DAC1, ADC2 and three DMA channels, then starts the
 * sweep. Call Tables_Init() and the Change_* routines first, so the engine
 * starts on defined data.
 */
void SweepEngine_Begin(void);

/* Where the DMA currently is in the table, 0..271. */
uint16_t SweepEngine_Index(void);

/* True while a current or power trip is holding the X DAC off. */
bool SweepEngine_FaultLatched(void);

/* ------------------------------------------------------------- channel ----
 *
 * Which measuring channel the optoMOS relays hand to the front end.
 * Written by the outer loop from the front panel buttons; read in the
 * interrupt that performs the switch.
 */
typedef enum {
    CHANNEL_A   = 0,
    CHANNEL_B   = 1,
    CHANNEL_ALT = 2     /* swap channels at every field boundary */
} ChannelMode;

extern volatile uint8_t Channel_Mode;

/*
 * Marker positions in table-index units, mirrored from the control table.
 * Both markers sit on the Y step Selected_Trace names; these say where along
 * the X sweep. Read in the per-beat interrupt.
 */
extern volatile uint16_t Marker1_Position;
extern volatile uint16_t Marker2_Position;

/* Which channel is on the front end right now. Follows Channel_Mode; in
 * CHANNEL_ALT it is whichever half of the interlace is being drawn. */
bool SweepEngine_ChannelIsB(void);

/*
 * Trip thresholds, both in raw ADC counts. PowerLimit is compared against
 * sample * XDAC[index], so it carries the units of both.
 */
extern volatile uint16_t CurrentLimit;
extern volatile uint32_t PowerLimit;

/*
 * Called from the per-beat interrupt when a trip fires. Defined by the
 * application, not here. Keep them short - they run at the beat rate.
 */
void OverCurrent_Handler(uint16_t sample);
void OverPower_Handler(uint32_t product);

#ifdef __cplusplus
}
#endif

#endif /* SWEEP_ENGINE_H */
