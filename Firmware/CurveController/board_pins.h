#ifndef BOARD_PINS_H
#define BOARD_PINS_H
/*
 * board_pins.h - pin map. Single point of truth; no other file names a pin.
 *
 * Target: STM32G474, LQFP64, our own board.
 *
 * !! PROVISIONAL !! Chosen here, not read off a netlist. The one assignment
 * that is not free to move is the HSIO block: those five pins must live in one
 * GPIO bank and, ideally, at bit 0, because the DMA writes them as a single
 * BSRR store and a shift of zero makes the table word usable as-is.
 */

/* ------------------------------------------------------------ HSIO block --
 *
 * Five outputs in GPIOB, contiguous from bit 0, written by DMA as one atomic
 * BSRR store. Three are claimed, two are spare.
 *
 * PB3 is JTDO and PB4 is NJTRST. Both are free as GPIO while debugging over
 * SWD, which is what the SWD pins PA13/PA14 give us. PB4 carries a reset-state
 * pull-up, so it idles high until setup() drives it.
 */
#define HSIO_GPIO_PORT      GPIOB
#define HSIO_GPIO_SHIFT     0      /* bit 0 of the port; keep it zero */

#define HSIO_PIN_MARKER1_POS PB0   /* HSIO bit 0 */
#define HSIO_PIN_MARKER1_NEG PB1   /* HSIO bit 1 */
#define HSIO_PIN_BLANKING    PB2   /* HSIO bit 2 */
#define HSIO_PIN_MARKER2_POS PB3   /* HSIO bit 3 */
#define HSIO_PIN_MARKER2_NEG PB4   /* HSIO bit 4 */

/* ------------------------------------------------------- channel select ---
 *
 * Drives the optoMOS relays that pick which measuring channel reaches the
 * front end. Same bank as the HSIO block on purpose: setting one line and
 * clearing the other is then a single BSRR store, so the pair can never be
 * observed half-changed.
 *
 * Deliberately NOT part of the HSIO block. These are static for a whole field
 * where HSIO changes every beat, and keeping them out leaves the two spare
 * HSIO bits free for something that actually needs the DMA.
 */
#define RELAY_GPIO_PORT     GPIOB
#define PIN_DRIVE_RELAY_A   PB5
#define PIN_DRIVE_RELAY_B   PB6
#define RELAY_A_BIT         (1u << 5)
#define RELAY_B_BIT         (1u << 6)

/* --------------------------------------------------------------- analog ---
 *
 * DAC1 is the only DAC with two externally routed channels on this package.
 */
#define PIN_XDAC            PA4    /* DAC1_OUT1 - X sweep, "DAC0" in the spec */
#define PIN_YDAC            PA5    /* DAC1_OUT2 - Y step                      */

/*
 * Current sense goes to ADC2, not ADC1: the Arduino core's analogRead() owns
 * ADC1, and the sweep engine needs a converter it can drive from a timer
 * without fighting the core over it.
 */
#define PIN_CURRENT_SENSE   PA0    /* ADC2_IN1 */
#define CURRENT_SENSE_ADC_CHANNEL 1u

/*
 * Measurement input: the analog multiplexer's output, sampled once per field at
 * a marker point. On ADC1 rather than ADC2 so it is independent of the per-beat
 * fault conversion - the two would otherwise have to share one sequence and the
 * fault check would pay for the measurement on every single beat.
 *
 * Taking ADC1 means the Arduino core's analogRead() must not be used.
 */
#define PIN_MEAS_IN         PA1    /* ADC1_IN2, multiplexer output */
#define MEAS_ADC_CHANNEL    2u

/*
 * Multiplexer select. Two lines, so four inputs are addressable; two are used.
 * Same bank as everything else, so a position change is one BSRR store.
 */
#define MUX_GPIO_PORT       GPIOB
#define PIN_MUX_SEL0        PB11
#define PIN_MUX_SEL1        PB12
#define MUX_SEL_SHIFT       11u
#define MUX_SEL_MASK        0x03u

/* ---------------------------------------------------------- front panel ---
 *
 * The encoder phases go to TIM3 in encoder mode, which debounces them in
 * hardware with the input filter - see frontpanel.cpp.
 */
#define PIN_ENC_PHASE_A     PA6    /* TIM3_CH1, AF2 */
#define PIN_ENC_PHASE_B     PA7    /* TIM3_CH2, AF2 */
#define PIN_ENC_BUTTON      PA8    /* active low, software debounced */

#define PIN_I2C_SCL         PB8    /* I2C1, AF4 */
#define PIN_I2C_SDA         PB9    /* I2C1, AF4 */
#define PIN_I2C_IRQ         PB10   /* active low interrupt from the key expander */

/* ------------------------------------------------------------- reserved ---
 * PA11/PA12  USB D-/D+
 * PA13/PA14  SWDIO/SWCLK
 */

#endif /* BOARD_PINS_H */
