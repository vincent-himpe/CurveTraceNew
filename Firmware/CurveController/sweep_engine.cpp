/*
 * sweep_engine.cpp - the DMA-driven sweep, and the marker measurement.
 *
 * Three DMA channels hang off one timer:
 *
 *   TIM6 update ---+--> DAC1_CH1 request --> DMA1_CH2: XDAC_shadow -> DHR12R1
 *                  +--> TIM6_UP request   --> DMA1_CH1: HSIO_shadow -> GPIOB BSRR
 *                  +--> ADC2 trigger      --> per-beat interrupt, fault checks
 *
 *   TIM7 update ------> DAC1_CH2 request --> DMA1_CH3: YDAC       -> DHR12R2
 *
 * The X DAC and the HSIO block are both fed from the same TIM6 update event, so
 * a table index reaches the DAC and the output pins in the same beat, which is
 * what the spec means by "one DMA cycle". They are separate DMA channels
 * because they have different widths and different destinations; the atomicity
 * that matters is within the HSIO write, and that is one 32-bit BSRR store.
 *
 * TIM7 runs at exactly 1/272 of TIM6 off the same APB clock, so the Y step
 * advances once per X sweep. Two timers on one clock with proportional periods
 * cannot drift apart; they can only start a couple of cycles out of phase,
 * which is what the back-to-back CEN writes at the end of SweepEngine_Begin()
 * cost. A couple of cycles out of 272 beats does not matter for a Y step.
 *
 * Everything here is direct register work rather than HAL handles. That is not
 * a preference: the Arduino core already defines HAL_ADC_MspInit,
 * HAL_DAC_MspInit and HAL_TIM_Base_MspInit for its own analogRead() and
 * HardwareTimer, so a second definition would not link, and the core's versions
 * configure pins from their own globals.
 */

#include <Arduino.h>
#include <string.h>

#include "board_pins.h"
#include "sweep_engine.h"
#include "measure.h"
#include "Helpers.h"

/* ============================================================== shadows == */

/*
 * The DMA never reads the working tables. It reads these, rebuilt during the
 * retrace so a half-finished Change_X_Sweep() can never reach the beam.
 *
 * XDAC_shadow is one frame long: every frame sweeps X identically.
 *
 * HSIO_shadow is a whole FIELD long - six frames, 6528 bytes - and that is the
 * one structural consequence of Selected_Trace. The markers appear on exactly
 * one Y step, so the HSIO stream is no longer the same on every frame, and a
 * 272-entry table shared by all six cannot say that. Making the DMA walk a
 * field-long buffer keeps the markers hardware-timed and jitter-free; the
 * alternative, driving them from this interrupt, would have put every marker
 * edge a variable ADC conversion behind the beam.
 *
 * Entries hold finished BSRR words: set bits low, clear bits high.
 */
static uint16_t XDAC_shadow[TABLE_LEN];
static uint32_t HSIO_shadow[FIELD_BEATS];

static void rebuildXShadow(void)
{
    memcpy(XDAC_shadow, XDAC, sizeof XDAC_shadow);
}

/*
 * Build one frame's worth of HSIO words.
 *
 * The whole of Selected_Trace is expressed by one AND: on every frame but the
 * chosen one the marker bits are struck out of both masks, which under this
 * encoding means "say nothing about these pins". Saying nothing leaves them
 * where they were, and they were low, so no marker appears. Blanking survives
 * because it is not in HSIO_MARKER_BITS.
 */
static void rebuildHsioSegment(uint8_t segment)
{
    const uint16_t gate = (segment == Selected_Trace)
                          ? (uint16_t)HSIO_PIN_MASK
                          : (uint16_t)(HSIO_PIN_MASK & ~HSIO_MARKER_BITS);

    uint32_t *dst = &HSIO_shadow[(uint32_t)segment * TABLE_LEN];

    for (uint16_t i = 0u; i < TABLE_LEN; i++) {
        const uint16_t entry   = HSIO[i];
        const uint32_t setMask = (uint32_t)((entry >> HSIO_SET_SHIFT) & gate);
        const uint32_t clrMask = (uint32_t)((entry >> HSIO_CLR_SHIFT) & gate);

        dst[i] = (setMask << HSIO_GPIO_SHIFT) |
                 ((clrMask << HSIO_GPIO_SHIFT) << 16);
    }
}

static void rebuildAll(void)
{
    rebuildXShadow();
    for (uint8_t seg = 0u; seg < YDAC_STEPS; seg++) {
        rebuildHsioSegment(seg);
    }
}

/* ================================================================ state == */

volatile uint16_t CurrentLimit = 0xFFFFu;   /* wide open until configured */
volatile uint32_t PowerLimit   = 0xFFFFFFFFul;

static volatile bool     faultLatched = false;
static volatile uint16_t prevIndex    = 0u;

/*
 * Channel selection.
 *
 * fieldEndPending is raised by the Y DMA's transfer-complete interrupt, which
 * fires as the last YDAC entry is loaded - the authoritative field boundary.
 * The switch itself is deferred to the retrace crossing in the per-beat
 * interrupt, so the relays move while the beam is blanked.
 *
 * Deriving the boundary from the DMA rather than a software frame counter
 * matters: a counter that ever slipped a frame would silently drift the
 * channel swap into the middle of a field and stay there.
 */
volatile uint8_t Channel_Mode = (uint8_t)CHANNEL_A;

static volatile bool channelIsB      = false;
static volatile bool fieldEndPending = false;

/* Rebuild is staged one frame-segment per retrace; see the retrace block. */
static uint8_t rebuildRemaining = 0u;

/* The beat after the retrace starts. Re-arms the X DAC, per spec. */
#define REARM_INDEX     257u

/* ========================================================== measurement ==*/

MeasTable        Meas_Table;
volatile uint8_t Table_Ready       = 0u;
volatile uint8_t Meas_BothChannels = 0u;

/* Marker positions, mirrored from the control table by the main loop. */
volatile uint16_t Marker1_Position = 128u;
volatile uint16_t Marker2_Position = 192u;

/*
 * Four slots, one ADC reading each, one reading per field.
 *
 *   0  marker 1, Base_Return       -> Marker1_YReturn
 *   1  marker 1, Collector_Return  -> Marker1_XReturn
 *   2  marker 2, Base_Return       -> Marker2_YReturn
 *   3  marker 2, Collector_Return  -> Marker2_XReturn
 */
#define MEAS_SLOTS  4u

static MeasTable        measShadow;
static volatile uint8_t measSlot        = 0u;
static volatile uint8_t slotChannelsGot = 0u;   /* bit0 = A filled, bit1 = B */
static volatile bool    frameIsSelected = false;
static volatile bool    collectPending  = false;
static volatile uint8_t frameChannelIsB = 0u;
static uint16_t         capturedX       = 0u;
static uint16_t         capturedY       = 0u;

static inline uint16_t slotMarkerIndex(uint8_t slot)
{
    return (slot < 2u) ? Marker1_Position : Marker2_Position;
}

static inline MuxPosition slotMux(uint8_t slot)
{
    /* Slots 0 and 2 read the base return, 1 and 3 the collector return. */
    return ((slot & 1u) == 0u) ? MUX_BASE_RETURN : MUX_COLLECTOR_RETURN;
}

static inline void muxSelect(MuxPosition pos)
{
    const uint32_t bits = ((uint32_t)pos & MUX_SEL_MASK) << MUX_SEL_SHIFT;
    const uint32_t mask = (uint32_t)MUX_SEL_MASK << MUX_SEL_SHIFT;
    MUX_GPIO_PORT->BSRR = bits | ((mask & ~bits) << 16);
}

static void storeSample(uint8_t slot, bool isB, uint16_t sample)
{
    MeasColumn *col = isB ? &measShadow.Channel_B : &measShadow.Channel_A;

    switch (slot) {
    case 0u:
        col->Marker1_YDrive  = capturedY;
        col->Marker1_YReturn = sample;
        break;
    case 1u:
        col->Marker1_XDrive  = capturedX;
        col->Marker1_XReturn = sample;
        break;
    case 2u:
        col->Marker2_YDrive  = capturedY;
        col->Marker2_YReturn = sample;
        break;
    default:
        col->Marker2_XDrive  = capturedX;
        col->Marker2_XReturn = sample;
        break;
    }
}

/*
 * A slot is finished once every channel that needs it has been sampled: both in
 * alternate mode, only the live one otherwise. The channel flips every field,
 * so in alternate mode a slot takes two fields and the whole sweep takes eight.
 */
static inline uint8_t requiredChannels(void)
{
    if (Channel_Mode == (uint8_t)CHANNEL_ALT) {
        return 0x03u;
    }
    return channelIsB ? 0x02u : 0x01u;
}

static void publishTable(void)
{
    Meas_BothChannels = (Channel_Mode == (uint8_t)CHANNEL_ALT) ? 1u : 0u;
    Meas_Table        = measShadow;      /* the ping-pong copy */
    Table_Ready       = 1u;              /* held until Process_Table clears it */
}

/* =========================================================== bring-up ==== */

static void clocksOn(void)
{
    RCC->AHB1ENR  |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;

    /* DAC1 sits on AHB2 on this family, alongside the GPIO banks and the ADCs,
     * not on APB1 where the DAC lives on most other STM32 parts. */
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN |
                     RCC_AHB2ENR_ADC12EN | RCC_AHB2ENR_DAC1EN;

    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM6EN | RCC_APB1ENR1_TIM7EN;
    (void)RCC->APB1ENR1;                 /* let the enable land before use */
}

static void gpioSetup(void)
{
    /*
     * HSIO block: five push-pull outputs at the bottom of GPIOB, driven only
     * by the DMA from here on. Very high speed because the marker pulses are
     * two beats wide and want clean edges.
     */
    const uint32_t pins = HSIO_PIN_MASK << HSIO_GPIO_SHIFT;

    for (uint32_t bit = 0u; bit < 5u; bit++) {
        const uint32_t pin = HSIO_GPIO_SHIFT + bit;
        HSIO_GPIO_PORT->MODER   = (HSIO_GPIO_PORT->MODER & ~(3ul << (pin * 2u)))
                                  | (1ul << (pin * 2u));      /* output      */
        HSIO_GPIO_PORT->OSPEEDR = (HSIO_GPIO_PORT->OSPEEDR & ~(3ul << (pin * 2u)))
                                  | (3ul << (pin * 2u));      /* very high   */
    }
    HSIO_GPIO_PORT->OTYPER &= ~pins;                          /* push-pull   */
    HSIO_GPIO_PORT->BSRR    = pins << 16;                     /* start low   */

    /* Relay drives: ordinary push-pull outputs in the same bank, so the pair
     * changes in one store. Start on channel A. */
    for (uint32_t pin = 5u; pin <= 6u; pin++) {
        RELAY_GPIO_PORT->MODER = (RELAY_GPIO_PORT->MODER & ~(3ul << (pin * 2u)))
                                 | (1ul << (pin * 2u));
    }
    RELAY_GPIO_PORT->OTYPER &= ~(RELAY_A_BIT | RELAY_B_BIT);
    RELAY_GPIO_PORT->BSRR    = RELAY_A_BIT | (RELAY_B_BIT << 16);

    /* Multiplexer select lines. */
    for (uint32_t pin = MUX_SEL_SHIFT; pin <= MUX_SEL_SHIFT + 1u; pin++) {
        MUX_GPIO_PORT->MODER = (MUX_GPIO_PORT->MODER & ~(3ul << (pin * 2u)))
                               | (1ul << (pin * 2u));
    }
    muxSelect(MUX_BASE_RETURN);

    /* PA0 current sense, PA1 mux output, PA4 X DAC, PA5 Y DAC: all analog. */
    GPIOA->MODER |= (3ul << (0u * 2u)) | (3ul << (1u * 2u)) |
                    (3ul << (4u * 2u)) | (3ul << (5u * 2u));
}

static void timerSetup(void)
{
    /*
     * APB1 runs at HCLK because SystemClock_Config sets APB1CLKDivider to 1, so
     * the timer clock is SystemCoreClock with no x2 prescaler correction.
     *
     * beatTicks has to fit ARR, which is 16 bits on both of these timers. At
     * 170 MHz that puts a floor of about 10 Hz on SCREEN_REFRESH_HZ - far below
     * anything usable - so it is left as a note rather than a runtime check.
     *
     * Rounded to nearest, not truncated: at 600 Hz the exact figure is 1041.67
     * and rounding halves the error for the cost of one add.
     */
    const uint32_t beatTicks = (SystemCoreClock + (SWEEP_BEAT_HZ / 2u))
                               / SWEEP_BEAT_HZ;

    TIM6->CR1  = 0u;
    TIM6->PSC  = 0u;
    TIM6->ARR  = beatTicks - 1u;
    TIM6->CR2  = TIM_CR2_MMS_1;          /* TRGO on update */
    TIM6->DIER = TIM_DIER_UDE;           /* update also raises a DMA request */
    TIM6->EGR  = TIM_EGR_UG;             /* load PSC/ARR now */

    /*
     * One Y step per full X frame, so TIM7's period must be TABLE_LEN beats.
     * That product is about 236000 ticks and ARR is 16 bits, so the factor of
     * 272 goes in the prescaler and the beat count stays in ARR:
     * period = (PSC + 1) * (ARR + 1) = TABLE_LEN * beatTicks.
     */
    TIM7->CR1 = 0u;
    TIM7->PSC = TABLE_LEN - 1u;
    TIM7->ARR = beatTicks - 1u;
    TIM7->CR2 = TIM_CR2_MMS_1;
    TIM7->EGR = TIM_EGR_UG;
}

static void dacSetup(void)
{
    DAC1->CR = 0u;                       /* both channels off while we set up */

    /* Normal mode, output buffer on, connected to the external pin: all zero. */
    DAC1->MCR = 0u;

    /*
     * TSEL1 = 7 is TIM6_TRGO, TSEL2 = 2 is TIM7_TRGO. Spelled out of the
     * individual field bits rather than a shifted literal so a field that moves
     * between reference manual revisions cannot silently mean something else.
     */
    DAC1->CR = (DAC_CR_TSEL1_2 | DAC_CR_TSEL1_1 | DAC_CR_TSEL1_0) |
               DAC_CR_TEN1 | DAC_CR_DMAEN1 |
               (DAC_CR_TSEL2_1) |
               DAC_CR_TEN2 | DAC_CR_DMAEN2;

    DAC1->CR |= DAC_CR_EN1 | DAC_CR_EN2;
}

static void dmaChannel(DMA_Channel_TypeDef *ch, DMAMUX_Channel_TypeDef *mux,
                       uint32_t request, volatile void *periph,
                       const void *mem, uint16_t count, uint32_t widthCode,
                       uint32_t priority)
{
    ch->CCR   = 0u;                      /* must be disabled to reconfigure */
    ch->CPAR  = (uint32_t)periph;
    ch->CMAR  = (uint32_t)mem;
    ch->CNDTR = count;

    mux->CCR = request;

    ch->CCR = DMA_CCR_DIR                /* memory -> peripheral */
            | DMA_CCR_CIRC               /* wrap forever         */
            | DMA_CCR_MINC               /* walk the table       */
            | (widthCode << DMA_CCR_PSIZE_Pos)
            | (widthCode << DMA_CCR_MSIZE_Pos)
            | (priority  << DMA_CCR_PL_Pos);

    ch->CCR |= DMA_CCR_EN;
}

static void dmaSetup(void)
{
    /*
     * HSIO first and at the highest priority. If the two ever contend, the
     * output block is the one that must not slip: a late DAC sample smears a
     * pixel, a late blanking edge writes a retrace line across the screen.
     *
     * This one walks a whole field, so it wraps once per YDAC pass rather than
     * once per X sweep.
     */
    dmaChannel(DMA1_Channel1, DMAMUX1_Channel0, DMA_REQUEST_TIM6_UP,
               &HSIO_GPIO_PORT->BSRR, HSIO_shadow, FIELD_BEATS, 2u /*32 bit*/, 3u);

    dmaChannel(DMA1_Channel2, DMAMUX1_Channel1, DMA_REQUEST_DAC1_CHANNEL1,
               &DAC1->DHR12R1, XDAC_shadow, TABLE_LEN, 1u /*16 bit*/, 2u);

    dmaChannel(DMA1_Channel3, DMAMUX1_Channel2, DMA_REQUEST_DAC1_CHANNEL2,
               &DAC1->DHR12R2, YDAC, YDAC_LEN, 1u /*16 bit*/, 1u);

    /*
     * Transfer-complete on the Y channel is the field boundary: it fires once
     * per pass down YDAC, which is 120 Hz at the default settings. Cheap enough
     * to leave on permanently even in the static channel modes, where it costs
     * two stores and keeps the relay lines refreshed.
     */
    DMA1_Channel3->CCR |= DMA_CCR_TCIE;
    NVIC_SetPriority(DMA1_Channel3_IRQn, 2);   /* below the per-beat check */
    NVIC_EnableIRQ(DMA1_Channel3_IRQn);
}

extern "C" void DMA1_Channel3_IRQHandler(void)
{
    DMA1->IFCR = DMA_IFCR_CTCIF3;
    fieldEndPending = true;
}

/*
 * A field has ended: pick the channel for the next one.
 *
 * Runs from the retrace, so the relays get the blanking window to settle. At
 * the default 720 Hz frame that window is 16 beats, about 82 us - check it
 * against the optoMOS turn-on and turn-off times, because anything slower
 * shows up as a corrupted first curve.
 *
 * Both lines move in one BSRR store. If the parts turn off slower than they
 * turn on, that leaves a brief window with both conducting; splitting it into
 * clear-both-then-set-one across two retrace indices is the fix, but only if
 * the relays are fast enough to make it worthwhile.
 */
static inline void applyChannel(void)
{
    switch (Channel_Mode) {
    case CHANNEL_B:   channelIsB = true;        break;
    case CHANNEL_ALT: channelIsB = !channelIsB; break;
    case CHANNEL_A:
    default:          channelIsB = false;       break;
    }

    RELAY_GPIO_PORT->BSRR = channelIsB
                            ? (RELAY_B_BIT | (RELAY_A_BIT << 16))
                            : (RELAY_A_BIT | (RELAY_B_BIT << 16));
}

bool SweepEngine_ChannelIsB(void)
{
    return channelIsB;
}

/* =============================================================== ADC =====*/

/*
 * ADC2: the per-beat fault conversion, hardware triggered off TIM6.
 * ADC1: the measurement conversion, started by software at a marker.
 */
static void adcEnable(ADC_TypeDef *adc)
{
    adc->CR &= ~ADC_CR_DEEPPWD;          /* out of deep power down first */
    adc->CR |= ADC_CR_ADVREGEN;
    delayMicroseconds(20);               /* regulator startup, datasheet */

    adc->CR &= ~ADC_CR_ADCALDIF;         /* calibrate single-ended, disabled */
    adc->CR |= ADC_CR_ADCAL;
    while ((adc->CR & ADC_CR_ADCAL) != 0u) { }

    adc->ISR = ADC_ISR_ADRDY;
    adc->CR |= ADC_CR_ADEN;
    while ((adc->ISR & ADC_ISR_ADRDY) == 0u) { }
}

static void adcSetup(void)
{
    /* ADC kernel clock: HCLK/4. At 170 MHz that is 42.5 MHz, inside the 60 MHz
     * ceiling, and needs no RCC clock-source selection. */
    ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~ADC_CCR_CKMODE_Msk)
                        | ADC_CCR_CKMODE_1 | ADC_CCR_CKMODE_0;

    /* ---- ADC2: fault sense, one channel, triggered by TIM6 ---- */
    adcEnable(ADC2);

    /* EXTSEL 13 is TIM6_TRGO on this part; EXTEN 01 is rising edge. */
    ADC2->CFGR = (13ul << ADC_CFGR_EXTSEL_Pos)
               | ADC_CFGR_EXTEN_0
               | ADC_CFGR_OVRMOD;        /* a missed sample is stale, not fatal */

    ADC2->SQR1  = (CURRENT_SENSE_ADC_CHANNEL << ADC_SQR1_SQ1_Pos);  /* L=0 */
    ADC2->SMPR1 = (2ul << (CURRENT_SENSE_ADC_CHANNEL * 3u));        /* 12.5 cyc */

    ADC2->IER = ADC_IER_EOCIE;
    NVIC_SetPriority(ADC1_2_IRQn, 1);    /* above the Arduino tick */
    NVIC_EnableIRQ(ADC1_2_IRQn);

    ADC2->CR |= ADC_CR_ADSTART;

    /* ---- ADC1: measurement, software triggered, polled ---- */
    adcEnable(ADC1);

    ADC1->CFGR  = ADC_CFGR_OVRMOD;       /* software trigger, single shot */
    ADC1->SQR1  = (MEAS_ADC_CHANNEL << ADC_SQR1_SQ1_Pos);

    /* Longest sample time. The multiplexer's on-resistance in series with the
     * ADC's sampling capacitor is a far slower RC than the direct current
     * sense, and there is a whole field of slack here to pay for it. */
    ADC1->SMPR1 = (7ul << (MEAS_ADC_CHANNEL * 3u));

    /* No interrupt: the result is picked up on the following beat. */
}

void SweepEngine_Begin(void)
{
    clocksOn();
    gpioSetup();

    memset(&measShadow, 0, sizeof measShadow);
    memset(&Meas_Table, 0, sizeof Meas_Table);

    rebuildAll();                        /* start on the tables as they stand */
    Tables_Dirty = 0u;

    timerSetup();
    dacSetup();
    dmaSetup();
    adcSetup();

    /* Back to back, so the two timers start within a couple of cycles. */
    TIM6->CR1 |= TIM_CR1_CEN;
    TIM7->CR1 |= TIM_CR1_CEN;
}

/* =============================================================== status == */

uint16_t SweepEngine_Index(void)
{
    const uint32_t remaining = DMA1_Channel2->CNDTR;

    /* CNDTR counts down from TABLE_LEN and reloads at zero. */
    if ((remaining == 0u) || (remaining > TABLE_LEN)) {
        return 0u;
    }
    return (uint16_t)(TABLE_LEN - remaining);
}

/*
 * Which frame of the field the HSIO DMA is playing, 0..YDAC_STEPS-1.
 *
 * Taken from the DMA rather than a counter, for the same reason the field
 * boundary is: it cannot slip. Costs a division, so it is called once per
 * frame, from the retrace, and never in the hot path.
 */
static uint8_t currentFrame(void)
{
    const uint32_t remaining = DMA1_Channel1->CNDTR;

    if ((remaining == 0u) || (remaining > FIELD_BEATS)) {
        return 0u;
    }
    return (uint8_t)((FIELD_BEATS - remaining) / TABLE_LEN);
}

bool SweepEngine_FaultLatched(void)
{
    return faultLatched;
}

/* ============================================================ fault path ==*/

/*
 * Kill the X DAC and blank the beam, now, in as few stores as possible.
 *
 * The blanking write is a bare BSRR set. It survives every following DMA beat
 * because indices 0..255 of the HSIO table name bit 2 in neither their set mask
 * nor their clear mask - see the note in tables.h. Index 271 clears it, which
 * is exactly where the fault should end.
 */
static inline void trip(void)
{
    DAC1->CR &= ~DAC_CR_EN1;
    HSIO_GPIO_PORT->BSRR = (uint32_t)HSIO_BLANKING << HSIO_GPIO_SHIFT;
    faultLatched = true;
}

/* ============================================================== per beat ==*/

extern "C" void ADC1_2_IRQHandler(void)
{
    if ((ADC2->ISR & ADC_ISR_EOC) == 0u) {
        ADC2->ISR = ADC2->ISR;           /* not ours, or an overrun: clear it */
        return;
    }

    const uint16_t sample = (uint16_t)ADC2->DR;   /* reading DR clears EOC */
    const uint16_t index  = SweepEngine_Index();

    /* ---------------------------------------------------------- faults --- */

    if (!faultLatched && (index < SWEEP_POINTS)) {
        if (sample > CurrentLimit) {
            trip();
            OverCurrent_Handler(sample);
        } else {
            /*
             * Power as the product of this sample and the X value that produced
             * it. The spec calls it "a small integer multiply with the read
             * current" without naming the multiplicand; the X DAC word is the
             * only quantity in the beat that makes the product a power.
             */
            const uint32_t product = (uint32_t)sample * (uint32_t)XDAC_shadow[index];
            if (product > PowerLimit) {
                trip();
                OverPower_Handler(product);
            }
        }
    }

    /* ----------------------------------------------------- measurement --- */

    /*
     * Only on the trace the user selected, and only while the previous table
     * has been consumed - Table_Ready being set is what holds acquisition off,
     * which is the collection half of the ping-pong.
     *
     * One reading per field: start the conversion at the marker, collect it on
     * the next beat. The marker pulse is two beats wide, so a conversion
     * started on its leading edge samples inside it.
     */
    if (frameIsSelected && (Table_Ready == 0u)) {
        const uint16_t markerIdx = slotMarkerIndex(measSlot);

        if (index == markerIdx) {
            capturedX = XDAC_shadow[index];
            capturedY = YDAC[Selected_Trace];
            ADC1->CR |= ADC_CR_ADSTART;
            collectPending = true;

        } else if (collectPending && (index == (uint16_t)(markerIdx + 1u))) {
            collectPending = false;

            if ((ADC1->ISR & ADC_ISR_EOC) != 0u) {
                storeSample(measSlot, frameChannelIsB != 0u, (uint16_t)ADC1->DR);
                slotChannelsGot |= frameChannelIsB ? 0x02u : 0x01u;

                if ((slotChannelsGot & requiredChannels()) == requiredChannels()) {
                    slotChannelsGot = 0u;
                    measSlot++;

                    if (measSlot >= MEAS_SLOTS) {
                        measSlot = 0u;
                        publishTable();
                    }
                }
            }
        }
    }

    /* --------------------------------------------------------- retrace --- */

    /*
     * Two edges in the retrace window, both detected as crossings so a beat
     * missed under load cannot skip them. The wrap from 271 back to 0 satisfies
     * neither, which is what we want.
     */
    const uint16_t prev = prevIndex;

    if ((prev < RETRACE_START) && (index >= RETRACE_START)) {
        const uint8_t frameEnding = currentFrame();
        const uint8_t frameNext   = (uint8_t)((frameEnding + 1u) % YDAC_STEPS);

        /* Channel first: it is the only thing here with an external settling
         * time, so give it the whole retrace rather than what is left of it. */
        if (fieldEndPending) {
            fieldEndPending = false;
            applyChannel();
        }

        /*
         * Arm the next frame. Latching the decision here rather than dividing
         * on every beat keeps the measurement test in the hot path down to one
         * boolean, and hands the multiplexer the rest of the retrace plus the
         * run up to the marker - hundreds of microseconds - to settle.
         */
        frameIsSelected = (frameNext == Selected_Trace);
        collectPending  = false;

        if (frameIsSelected) {
            frameChannelIsB = channelIsB ? 1u : 0u;
            muxSelect(slotMux(measSlot));
        }

        /*
         * Shadow rebuild, one frame-segment per retrace.
         *
         * A whole field is 1632 entries, about 96 us of work, which does not
         * fit the 82 us window; one segment is about 13 us and does. Six
         * retraces - one field, 8.3 ms - completes the change, which is
         * imperceptible against a hand on a knob.
         *
         * Segment frameEnding+2 is the target because the DMA is inside
         * frameEnding right now and enters frameEnding+1 next; +2 is the
         * earliest one it cannot be touching. Stepping by one per retrace
         * covers all six.
         */
        if ((Tables_Dirty != 0u) && (rebuildRemaining == 0u)) {
            rebuildXShadow();            /* retrace entries are zero either way */
            rebuildRemaining = YDAC_STEPS;
            Tables_Dirty     = 0u;
        }

        if (rebuildRemaining != 0u) {
            rebuildHsioSegment((uint8_t)((frameEnding + 2u) % YDAC_STEPS));
            rebuildRemaining--;
        }
    }

    if ((prev < REARM_INDEX) && (index >= REARM_INDEX)) {
        if (faultLatched) {
            DAC1->CR |= DAC_CR_EN1;
            faultLatched = false;
        }
    }

    prevIndex = index;
}
