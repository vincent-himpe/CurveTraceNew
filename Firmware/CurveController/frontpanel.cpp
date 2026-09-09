/*
 * frontpanel.cpp - rotary encoder, encoder button, I2C key bus.
 */

#include <Arduino.h>
#include <Wire.h>

#include "board_pins.h"
#include "frontpanel.h"
#include "Helpers.h"

/* ============================================================== encoder == */

/*
 * The encoder goes to TIM3 in quadrature mode rather than to a pin-change
 * interrupt, for two reasons. The counter cannot miss a transition however
 * long the main loop stalls, and the capture input filter debounces the
 * contacts in hardware: IC1F/IC2F = 0b1111 requires eight consecutive agreeing
 * samples at f_DTS/32 before an edge is accepted, which is a majority filter
 * of about 1.5 us at 170 MHz. That is longer than the contact bounce on the
 * detented encoders these panels use and costs no CPU at all.
 *
 * Encoder mode 3 counts every edge on both channels, so a detent that a
 * datasheet calls one click is four counts.
 */
#define ENCODER_COUNTS_PER_DETENT   4

/*
 * Proportional speed. The faster the knob turns, the more the value moves per
 * detent, so a 4000-count range is reachable without a sore wrist while a slow
 * turn still lands on an exact number.
 *
 * Read as: the first row whose interval is at least the measured one wins.
 */
typedef struct {
    uint16_t maxIntervalMs;
    uint16_t step;
} AccelRow;

static const AccelRow kAccel[] = {
    {     8u, 25u },     /* a deliberate spin      */
    {    15u, 10u },
    {    30u,  5u },
    {    60u,  2u },
    { 0xFFFFu, 1u },     /* one detent, one count  */
};

static uint16_t accelStep(uint32_t intervalMs)
{
    for (uint8_t i = 0u; i < (sizeof kAccel / sizeof kAccel[0]); i++) {
        if (intervalMs <= kAccel[i].maxIntervalMs) {
            return kAccel[i].step;
        }
    }
    return 1u;
}

static uint16_t lastCount    = 0u;
static int16_t  countRemain  = 0;
static uint32_t lastDetentMs = 0u;

static void encoderBegin(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM3EN;
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOAEN;
    (void)RCC->APB1ENR1;

    /* PA6 and PA7 to AF2 (TIM3_CH1/CH2), with pull-ups: most encoder modules
     * are bare contacts to ground. */
    for (uint32_t pin = 6u; pin <= 7u; pin++) {
        GPIOA->MODER   = (GPIOA->MODER   & ~(3ul << (pin * 2u))) | (2ul << (pin * 2u));
        GPIOA->PUPDR   = (GPIOA->PUPDR   & ~(3ul << (pin * 2u))) | (1ul << (pin * 2u));
        GPIOA->AFR[0]  = (GPIOA->AFR[0]  & ~(0xFul << (pin * 4u))) | (2ul << (pin * 4u));
    }

    TIM3->CR1  = 0u;
    /* CC1S/CC2S = 01 (mapped on TI1/TI2), IC1F/IC2F = 0b1111 (longest filter) */
    TIM3->CCMR1 = (1ul << 0) | (0xFul << 4) | (1ul << 8) | (0xFul << 12);
    TIM3->CCER  = 0u;                    /* both channels non-inverted */
    TIM3->SMCR  = 3ul;                   /* encoder mode 3: count both edges */
    TIM3->ARR   = 0xFFFFu;
    TIM3->CNT   = 0u;
    TIM3->CR1  |= TIM_CR1_CEN;

    lastCount = 0u;
}

static void encoderService(void)
{
    const uint16_t now  = (uint16_t)TIM3->CNT;
    const int16_t  diff = (int16_t)(now - lastCount);   /* wraps correctly */
    lastCount = now;

    if (diff == 0) {
        return;
    }

    countRemain += diff;

    int32_t detents = countRemain / ENCODER_COUNTS_PER_DETENT;
    if (detents == 0) {
        return;                          /* partway through a detent */
    }
    countRemain -= (int16_t)(detents * ENCODER_COUNTS_PER_DETENT);

    const uint32_t nowMs    = millis();
    const uint32_t interval = nowMs - lastDetentMs;
    lastDetentMs = nowMs;

    Control_Step(detents * (int32_t)accelStep(interval));
}

/* =============================================================== button == */

#define BUTTON_DEBOUNCE_MS  5u

static bool     btnRaw      = false;
static bool     btnStable   = false;
static uint32_t btnChangeMs = 0u;

static void buttonBegin(void)
{
    pinMode(PIN_ENC_BUTTON, INPUT_PULLUP);
    btnRaw      = false;
    btnStable   = false;
    btnChangeMs = millis();
}

static void buttonService(void)
{
    const bool pressed = (digitalRead(PIN_ENC_BUTTON) == LOW);

    if (pressed != btnRaw) {
        btnRaw      = pressed;
        btnChangeMs = millis();
        return;                          /* restart the settling window */
    }

    if ((btnStable != btnRaw) && ((millis() - btnChangeMs) >= BUTTON_DEBOUNCE_MS)) {
        btnStable = btnRaw;

        if (btnStable) {                 /* act on press, not release */
            SelectControl(NO_CONTROL);
            EncoderClicked();
        }
    }
}

/* ============================================================== I2C bus == */

static volatile bool i2cIrqFlag = false;

static void i2cIrqIsr(void)
{
    i2cIrqFlag = true;
}

static void i2cBegin(void)
{
    Wire.setSCL(PIN_I2C_SCL);
    Wire.setSDA(PIN_I2C_SDA);
    Wire.begin();                        /* controller mode */

    /* Active low, and the expander releases the line rather than driving it
     * high, so the pull-up is not optional. */
    pinMode(PIN_I2C_IRQ, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_I2C_IRQ), i2cIrqIsr, FALLING);
}

bool FrontPanel_I2cIrqPending(void)
{
    if (i2cIrqFlag) {
        i2cIrqFlag = false;
        return true;
    }
    return false;
}

/* ================================================================= api === */

void FrontPanel_Begin(void)
{
    encoderBegin();
    buttonBegin();
    i2cBegin();
    lastDetentMs = millis();
}

void FrontPanel_Service(void)
{
    encoderService();
    buttonService();
}
