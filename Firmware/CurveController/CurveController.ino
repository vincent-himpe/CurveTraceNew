/*
 * CurveController - CT9084 curve tracer controller.
 *
 * Target: STM32G474, LQFP64, on our own board. Arduino / STM32duino, USB CDC.
 *
 * Board selection is the generic part entry, not a Nucleo:
 *   Tools > Board               Generic STM32G4 series
 *   Tools > Board part number   Generic G474RETx
 *   Tools > USB support         CDC (generic 'Serial' supersede U(S)ART)
 *
 * Layout:
 *   Helpers.c        table maths and the control table. Pure C, no hardware.
 *   sweep_engine.*   TIM6/TIM7, both DACs, the HSIO block, the fault path.
 *   frontpanel.*     encoder, encoder button, I2C key bus.
 *   usb_identity.*   iProduct and the UID-derived serial.
 *   bootloader.*     jump to the ROM DFU loader.
 */

#include <string.h>
#include <ctype.h>
#include <stdio.h>

#include "usb_identity.h"
#include "bootloader.h"
#include "Helpers.h"
#include "sweep_engine.h"
#include "frontpanel.h"
#include "measure.h"

// ------------------------------------------------------------- identity ----

// HW_REV tracks the PCB revision, FW_REV this source. Kept as strings, not
// numbers, so a revision like "0001A" needs no code change.
static const char HW_REV[] = "0001";
static const char FW_REV[] = "0002";

// --------------------------------------------------------------- clocks ----

/*
 * 170 MHz from the internal 16 MHz HSI, and a separate HSI48 for USB. No
 * crystal is assumed: the front board's oscillator fit is not settled, and a
 * G474 reaches full speed and a compliant USB clock without one.
 *
 * HSI48 on its own is only accurate to about 1% at room temperature and worse
 * over the full range, against the 0.25% a full speed device is held to, so CRS
 * trims it against the host's start-of-frame packets. Without that the link
 * works on the bench and fails on somebody else's hub.
 *
 * If an HSE crystal does get fitted, only the oscillator half below changes.
 *
 * This overrides the weak definition in the variant, so it must keep C linkage.
 */
extern "C" void SystemClock_Config(void)
{
    RCC_OscInitTypeDef       osc    = {};
    RCC_ClkInitTypeDef       clk    = {};
    RCC_PeriphCLKInitTypeDef periph = {};
    RCC_CRSInitTypeDef       crs    = {};

    // 170 MHz is above the plain Scale 1 ceiling and needs boost mode.
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_HSI48;
    osc.HSIState            = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.HSI48State          = RCC_HSI48_ON;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM            = RCC_PLLM_DIV4;    // 16 / 4  = 4 MHz PLL input
    osc.PLL.PLLN            = 85;               // 4 * 85  = 340 MHz VCO
    osc.PLL.PLLP            = RCC_PLLP_DIV2;
    osc.PLL.PLLQ            = RCC_PLLQ_DIV2;
    osc.PLL.PLLR            = RCC_PLLR_DIV2;    // 340 / 2 = 170 MHz SYSCLK
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) { while (1) { } }

    clk.ClockType      = RCC_CLOCKTYPE_HCLK   | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;         // sweep_engine assumes this
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) { while (1) { } }

    periph.PeriphClockSelection = RCC_PERIPHCLK_USB;
    periph.UsbClockSelection    = RCC_USBCLKSOURCE_HSI48;
    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) { while (1) { } }

    // Trim HSI48 against USB SOF. Harmless to arm before the device is up; it
    // simply starts correcting once frames arrive.
    __HAL_RCC_CRS_CLK_ENABLE();
    crs.Prescaler             = RCC_CRS_SYNC_DIV1;
    crs.Source                = RCC_CRS_SYNC_SOURCE_USB;
    crs.Polarity              = RCC_CRS_SYNC_POLARITY_RISING;
    crs.ReloadValue           = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000U, 1000U);
    crs.ErrorLimitValue       = RCC_CRS_ERRORLIMIT_DEFAULT;
    crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
    HAL_RCCEx_CRSConfig(&crs);
}

// --------------------------------------------------------------- output ----

static void emit(const char *s)     { Serial.print(s); }
static void emitLine(const char *s) { Serial.print(s); Serial.print("\r\n"); }

static void replyErr(const char *why) { emit("ERR "); emitLine(why); }

// -------------------------------------------------------------- commands ---

static void cmdIdn(void)
{
    char buf[64];
    snprintf(buf, sizeof buf, "%s - HW %s FW %s",
             usbProductString(), HW_REV, FW_REV);
    emitLine(buf);
}

/*
 * Deferred rather than jumped inline. The dispatcher runs inside
 * "while (Serial.available())", and bootloaderJump() starts by calling
 * Serial.end(); tearing the CDC queue down mid-iteration reads from storage the
 * class driver has already released. Deferring to the top of loop() also gives
 * the acknowledgement time to actually reach the host before D+ drops - without
 * it the reply is written into a buffer that is freed before the IN transfer.
 */
static bool bootloaderPending = false;

static void cmdBootloader(void)
{
    emitLine("ENTERING BOOTLOADER");
    bootloaderPending = true;
}

static void cmdHelp(void);

/*
 * One row per command, carrying its own help text.
 *
 * The reference firmware kept its help in a separate hand-written block, and
 * the two drifted the moment a command was added. Here the help line lives in
 * the same row as the handler, so :HELP cannot go stale: adding a command means
 * adding its description in the same breath or leaving an obvious hole.
 */
struct Command {
    const char *name;
    void (*handler)(void);
    const char *help;
};

static const Command kCommands[] = {
    { ":IDN",        cmdIdn,        "identity string: product, hardware and firmware revision" },
    { ":HELP",       cmdHelp,       "this list"                                                },
    { ":BOOTLOADER", cmdBootloader, "jump to the ROM DFU loader"                               },
};

static const size_t kCommandCount = sizeof(kCommands) / sizeof(kCommands[0]);

static void cmdHelp(void)
{
    // Widest name plus two spaces, so the descriptions line up in a terminal.
    static const uint8_t kNameColumn = 14;

    for (size_t i = 0; i < kCommandCount; i++) {
        emit(kCommands[i].name);

        size_t pad = strlen(kCommands[i].name);
        while (pad < kNameColumn) { emit(" "); pad++; }

        emitLine(kCommands[i].help);
    }
}

// ---------------------------------------------------------------- parser ---

static const uint8_t LINE_MAX = 63;

static char    lineBuf[LINE_MAX + 1];
static uint8_t lineLen  = 0;
static bool    lineOver = false;      // line ran long; report once at the end

static void dispatch(char *line)
{
    // Trim leading and trailing whitespace, so a terminal that pads a line does
    // not turn it into a bogus command.
    while (*line == ' ' || *line == '\t') line++;

    char *end = line + strlen(line);
    while (end > line && (end[-1] == ' ' || end[-1] == '\t')) *--end = '\0';

    if (*line == 0) return;           // bare newline, say nothing

    if (*line != ':') {
        replyErr("commands start with a colon");
        return;
    }

    // Fold to upper case in place, so ":idn" is accepted too.
    for (char *p = line; *p != 0; p++) {
        *p = (char)toupper((unsigned char)*p);
    }

    for (size_t i = 0; i < kCommandCount; i++) {
        if (strcmp(line, kCommands[i].name) == 0) {
            kCommands[i].handler();
            return;
        }
    }

    replyErr("unknown command, try :HELP");
}

static void feedChar(char c)
{
    if (c == '\r' || c == '\n') {
        lineBuf[lineLen] = 0;

        if (lineOver) {
            replyErr("line too long");
        } else {
            dispatch(lineBuf);
        }

        lineLen  = 0;
        lineOver = false;
        return;
    }

    if (c == '\b' || c == 0x7F) {
        if (lineLen > 0) lineLen--;
        return;
    }

    if (c < ' ') return;              // ignore other control characters

    if (lineLen >= LINE_MAX) {
        lineOver = true;              // keep consuming until the terminator
        return;
    }

    lineBuf[lineLen++] = c;
}

// ---------------------------------------------------------------- banner ---

/*
 * A banner printed from setup() goes nowhere: the host has not opened the port
 * yet. Printing on the rising edge of DTR instead means whoever opens the port
 * sees who they are talking to.
 */
static void serviceBanner(void)
{
    static bool portWasOpen = false;
    const bool  portIsOpen  = (bool)Serial;

    if (portIsOpen && !portWasOpen) {
        cmdIdn();
        emit("serial ");
        emitLine(usbSerialString());
    }
    portWasOpen = portIsOpen;
}

// -------------------------------------------------------------- controls ---

/*
 * Starting bounds. Everything that ends up in a 12-bit DAC word tops out at
 * 4095; the rest are ranges the state machine will refine later.
 *
 * Rollover on the ones you scroll through, limit on the ones where running off
 * the end would be a surprise - nobody wants the current limit to wrap from
 * maximum to zero because they turned the knob one detent too far.
 */
struct ControlDefault {
    uint8_t  id;
    uint16_t lower;
    uint16_t upper;
    uint16_t value;
    uint8_t  option;
};

static const ControlDefault kControlDefaults[] = {
    { CTRL_X_SWEEP_END,   0,    4095, 4095, CTRL_OPTION_LIMIT    },
    { CTRL_Y_STEP_END,    0,    4095, 2048, CTRL_OPTION_LIMIT    },
    { CTRL_X_MARKER1,     0,     250,  128, CTRL_OPTION_LIMIT    },
    { CTRL_X_MARKER2,     0,     250,  192, CTRL_OPTION_LIMIT    },
    // Rollover: stepping off the last trace should land back on the first.
    { CTRL_SELECTED_TRACE, 0, YDAC_STEPS - 1, 0, CTRL_OPTION_ROLLOVER },
    { CTRL_CURRENT_LIMIT, 0,    4095, 4095, CTRL_OPTION_LIMIT    },
    { CTRL_POWER_LIMIT,   0,    4095, 4095, CTRL_OPTION_LIMIT    },
    // Rollover, because A / B / ALT is a three-way button choice that should
    // wrap rather than stick at either end.
    { CTRL_CHANNEL_MODE,  CHANNEL_A, CHANNEL_ALT, CHANNEL_A, CTRL_OPTION_ROLLOVER },
    { CTRL_DISPLAY_MODE,  0,       3,    0, CTRL_OPTION_ROLLOVER },
    { CTRL_TRIGGER_LEVEL, 0,    4095,    0, CTRL_OPTION_LIMIT    },
};

static void controlDefaults(void)
{
    for (size_t i = 0; i < sizeof kControlDefaults / sizeof kControlDefaults[0]; i++) {
        const ControlDefault *d = &kControlDefaults[i];
        Control_Set_Lower(d->id, d->lower);
        Control_Set_Upper(d->id, d->upper);
        Control_Set_Value(d->id, d->value);
        Control_Set_Options(d->id, d->option);
        Control_Clean(d->id);
    }
}

/*
 * Rebuild both markers from scratch.
 *
 * HSIO is zeroed first because Change_X_Marker only ever *adds* set/clear
 * actions - moving a marker would otherwise leave the old one behind. The
 * helpers are specified to touch no position other than the ones they are
 * given, so erasing is the caller's job, and doing it for both markers at once
 * is the only way to keep them independent.
 */
static void applyMarkers(void)
{
    memset(HSIO, 0, sizeof HSIO);
    Change_X_Marker(Control_Get_position(CTRL_X_MARKER1));
    Change_X_Marker2(Control_Get_position(CTRL_X_MARKER2));

    Marker1_Position = Control_Get_position(CTRL_X_MARKER1);
    Marker2_Position = Control_Get_position(CTRL_X_MARKER2);
}

static void applyTablesFromControls(void)
{
    Change_X_Sweep(Control_Get_position(CTRL_X_SWEEP_END));
    Change_Y_Sweep(Control_Get_position(CTRL_Y_STEP_END));
    Selected_Trace = (uint8_t)Control_Get_position(CTRL_SELECTED_TRACE);
    applyMarkers();
}

/*
 * The slow half of the system: the user turned a knob, so recompute whatever
 * that knob feeds. Runs at loop rate, which is far faster than a human.
 */
static void serviceControls(void)
{
    bool tablesChanged = false;

    if (Control_Is_Dirty(CTRL_X_SWEEP_END)) {
        Change_X_Sweep(Control_Get_position(CTRL_X_SWEEP_END));
        tablesChanged = true;
    }

    if (Control_Is_Dirty(CTRL_Y_STEP_END)) {
        // YDAC has no shadow - the DMA reads it directly - so this lands on the
        // next Y step with no Tables_Dirty round trip.
        Change_Y_Sweep(Control_Get_position(CTRL_Y_STEP_END));
    }

    // Either marker moving means rebuilding both, since they share one table.
    if (Control_Is_Dirty(CTRL_X_MARKER1) || Control_Is_Dirty(CTRL_X_MARKER2)) {
        applyMarkers();
        tablesChanged = true;
    }

    if (Control_Is_Dirty(CTRL_SELECTED_TRACE)) {
        // Only the gating changes, but the gate is baked into the shadow, so
        // the segments still have to be rebuilt.
        Selected_Trace = (uint8_t)Control_Get_position(CTRL_SELECTED_TRACE);
        tablesChanged  = true;
    }

    if (Control_Is_Dirty(CTRL_CHANNEL_MODE)) {
        // The engine reads this at the next field boundary; nothing to
        // reprogram, and no table rebuild.
        Channel_Mode = (uint8_t)Control_Get_position(CTRL_CHANNEL_MODE);
    }

    if (Control_Is_Dirty(CTRL_CURRENT_LIMIT)) {
        CurrentLimit = Control_Get_position(CTRL_CURRENT_LIMIT);
    }

    if (Control_Is_Dirty(CTRL_POWER_LIMIT)) {
        // The product the engine compares against is 12 bits by 12 bits, so a
        // 12-bit control scaled by 4096 spans the whole range it can reach.
        PowerLimit = (uint32_t)Control_Get_position(CTRL_POWER_LIMIT) * 4096ul;
    }

    if (tablesChanged) {
        // Picked up by the sweep engine at index 256 and copied into the
        // shadows during the retrace.
        Tables_Dirty = 1;
    }
}

// ---------------------------------------------------------------- faults ---

/*
 * Both run inside the per-beat ADC interrupt, so they count and get out. The
 * engine has already killed the X DAC and asserted blanking by the time either
 * is called; reporting is the main loop's job.
 */
static volatile uint32_t overCurrentTrips = 0;
static volatile uint32_t overPowerTrips   = 0;

void OverCurrent_Handler(uint16_t sample)
{
    (void)sample;
    overCurrentTrips++;
}

void OverPower_Handler(uint32_t product)
{
    (void)product;
    overPowerTrips++;
}

// ------------------------------------------------------------ measurement --

/*
 * The processing half of the ping-pong.
 *
 * Deliberately dispatched from here rather than called by the interrupt that
 * fills the table. The interrupt runs at the beat rate, and whatever the
 * calculation grows into does not belong there. The interlock is unaffected:
 * acquisition is held off by Table_Ready being set, and it stays set until
 * Process_Table clears it, wherever Process_Table happens to run.
 */
static void serviceMeasurement(void)
{
    if (Table_Ready) {
        Process_Table();
    }
}

/*
 * Called with a complete Meas_Table. Must clear Table_Ready when done with the
 * data - that is what releases the next collection sweep.
 *
 * The curve-fitting maths goes here. For now it only completes the handshake,
 * so acquisition keeps cycling.
 */
void Process_Table(void)
{
    Table_Ready = 0;
}

// ----------------------------------------------------------- front panel ---

/*
 * The encoder button parks the encoder and lands here. The selection state
 * machine that will pick the next control from the I2C key bus is not written
 * yet, so for now this only exists to be the one place it will go.
 */
void EncoderClicked(void)
{
}

// ------------------------------------------------------------------ main ---

void setup()
{
    // Order matters: the descriptor hooks must be installed before CDC_init(),
    // and Serial.begin() is what triggers that.
    usbIdentityBegin();
    Serial.begin(115200);

    Tables_Init();
    controlDefaults();
    applyTablesFromControls();

    CurrentLimit = Control_Get_position(CTRL_CURRENT_LIMIT);
    PowerLimit   = (uint32_t)Control_Get_position(CTRL_POWER_LIMIT) * 4096ul;
    Channel_Mode = (uint8_t)Control_Get_position(CTRL_CHANNEL_MODE);

    // Starts the DMA on the tables as they now stand.
    SweepEngine_Begin();
    FrontPanel_Begin();

    SelectControl(NO_CONTROL);
}

void loop()
{
    serviceBanner();

    while (Serial.available()) {
        feedChar((char)Serial.read());
        if (bootloaderPending) break;      // stop reading a doomed queue
    }

    if (bootloaderPending) {
        Serial.flush();
        delay(20);                         // let the IN transfer complete
        bootloaderJump();                  // does not return
    }

    FrontPanel_Service();
    serviceControls();
    serviceMeasurement();
}
