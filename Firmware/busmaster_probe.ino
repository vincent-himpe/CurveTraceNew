/*
 * Busmaster Probe - USB CDC bus driver, user I/O, and three-mode parser.
 *
 * Target   STM32F411CEU6, UFQFPN48.  25 MHz HSE, 96 MHz SYSCLK, 48 MHz USB.
 *          A 32.768 kHz crystal is fitted, which consumes PC14 and PC15.
 *
 * ---------------------------------------------------------------- pin map ---
 *
 * GPIOA[3:0]  bus control bank.  One BSRR store moves all four together.
 *   PA0  SCK_DRIVE  bit 0        PA2  SDA_DRIVE  bit 2
 *   PA1  SCK_Z      bit 1        PA3  SDA_Z      bit 3
 *
 * GPIOB  user I/O bank.  Outputs one BSRR store, inputs one IDR read.
 *   PB0..PB3    USER_OUT1..4        shift 0, so "OUT <h>"  maps straight on
 *   PB4..PB7    USER_OUT1_Z..4_Z    shift 4, so "OUTZ <h>" maps straight on
 *   PB12..PB15  USER_IN1..4         shift 12
 *
 *   PA4   BUS_INT           input, EXTI4, edge selected by INTPOL
 *   PA5   RESET_TARGET_IN   input, active low, EXTI5
 *   PA6   FORCESERIAL       input, pull-up, sampled once at reset, testpoint
 *   PA7   SDA_IN            input
 *   PA15  SCL_IN            input
 *   PB8   RST_DATA          output, NXU0101 A input, level to drive
 *   PB9   RST_OE            output, NXU0101 OE, low = target released
 *
 * Indicators, all active low.  NOT WIRED on this board revision: the logic and
 * timers below are live, only the pin I/O is compiled out by LEDS_WIRED.  That
 * holds these five pins in reserve rather than claiming them.
 *   PA8   RESET_LED         PA9   USB_ACTIVITY     PA10  BUS_ACTIVITY
 *   PB10  INT_LED           PC13  USB_ENUMERATED   (PC13 is active low, 3 mA)
 *
 * On this dev board PC13 carries a real LED, so HEARTBEAT_PC13 claims it as a
 * 0.5 Hz heartbeat off TIM3 instead.  The two uses are mutually exclusive and
 * the build refuses if both are enabled.
 *
 * Reserved: PA11/PA12 USB, PA13/PA14 SWD, PH0/PH1 25 MHz crystal,
 *           PC14/PC15 32 kHz crystal, PB2 is BOOT1 (10k pulldown on board).
 * 23 pins wired, 5 held for the indicators.  PB11 does not exist on UFQFPN48.
 *
 * ---------------------------------------------------------------- serial ---
 *
 * ST's Get_SerialNum() is not safe to rely on.  It folds UID[0]+UID[2] into the
 * first eight characters and takes the last four from the TOP sixteen bits of
 * UID[1], which are LOT_NUM[23:8] and therefore identical across a whole lot.
 * WAF_NUM, UID[1] bits 7:0, is discarded outright.  Two dice at the same X/Y
 * position on different wafers of one lot get byte-identical serials.
 *
 * So the serial is derived here instead: two hardware CRC32 passes over all
 * three UID words, the second with the words rotated, giving 8 + 4 hex
 * characters in which every one of the 96 UID bits participates.
 *
 *   FORCESERIAL low  -> SERIAL_DEFAULT, so a test bench always lands on the
 *                       same COM port instead of breeding new ones
 *   otherwise        -> the CRC derived serial
 *
 * SERIAL always reports the derived value, even while FORCESERIAL holds the
 * device on the default, so board test can read what it will become.
 *
 * ---------------------------------------------------------------- storage ---
 *
 * Name and owner sit in a .noinit RAM section: kept across a reset, lost on a
 * power cycle.  No flash, no wear, no stall.  SETOWNER's write-once rule is
 * therefore only enforced until the next power cycle.
 *
 * iProduct is always "BusMaster " plus a suffix, so two probes are never both
 * plain "BusMaster" on one host.  The suffix is the stored name if there is
 * one, otherwise the serial - which is what a cold start shows, since .noinit
 * comes up blank.  SETNAME and NONAME both re-enumerate so the change lands.
 *
 * ---------------------------------------------------------------- parsers ---
 *
 *   Immediate    startup mode.  Continuous, no terminator.
 *   Command      ':' enters, prompt driven, persistent.
 *   Interactive  '~' enters, prompt driven, persistent.
 *
 * The two terminal modes switch straight into each other with ':' and '~', and
 * EXIT or '#' drops either one back to Immediate.  Those are whole-line
 * commands, so the same characters inside a SETNAME string are just text.
 */

#include <string.h>
#include <stdio.h>
#include <HardwareTimer.h>

extern "C" {
#include "usbd_cdc_if.h"
#include "usbd_desc.h"
#include "usbd_ctlreq.h"
  extern USBD_HandleTypeDef hUSBD_Device_CDC;
}

// ------------------------------------------------------------ build knobs --

#define LEDS_WIRED         0    // 1 once the indicator LEDs are populated
#define USER_OUT_CHANNELS  4    // 2 frees PB2, PB3, PB6, PB7 if ever needed
#define HEARTBEAT_PC13     1    // this dev board has an LED on PC13

/*
 * PC13 cannot be both things at once.  On the production board it is
 * USB_ENUMERATED; on this dev board it is the heartbeat.  Fail the build rather
 * than let two owners fight over the same pad at runtime.
 */
#if LEDS_WIRED && HEARTBEAT_PC13
#error "PC13 is claimed by both USB_ENUMERATED and the heartbeat - pick one"
#endif

/*
 * Set in hal_conf_extra.h, not build_opt.h, because only the former reaches the
 * HAL.  Asserted here so a lost override fails the build instead of quietly
 * scaling every millis() timer by 25/8.
 */
#if !defined(HSE_VALUE) || (HSE_VALUE != 25000000U)
#error "HSE_VALUE must be 25000000 - check hal_conf_extra.h"
#endif

/*
 * Declared before the first function definition on purpose.  The Arduino
 * preprocessor hoists its generated prototypes to just above that point, which
 * here is SystemClock_Config, so any type appearing in a signature must be
 * visible this early or the generated prototype for rstDrive() will not compile.
 */
enum RstDrive : uint8_t { RST_HIZ, RST_DRIVE_HIGH, RST_DRIVE_LOW };

// ------------------------------------------------------------- identity ----

static const char HW_REV[] = "0001";
static const char FW_REV[] = "0014";

static const char PRODUCT_BASE[]   = "BusMaster";
static const char SERIAL_DEFAULT[] = "0123456789AB";

static const uint8_t SERIAL_LEN = 12;
static const uint8_t NAME_LEN   = 20;
static const uint8_t OWNER_LEN  = 40;

// ==========================================================================
//  Weak symbol overrides - both must be linked before USB comes up
// ==========================================================================

/*
 * HAL_PCD_MspInit walks this entire table and calls pin_function() on every
 * entry, so the stock version claims PA8 SOF, PA9 VBUS and PA10 ID as well as
 * D-/D+.  It does that inside Serial.begin(), silently undoing any pinMode()
 * setup() had already done on them.  Device mode needs only the data pair.
 */
// "extern" is load bearing: a plain "const" array at namespace scope would get
// internal linkage in C++ and quietly fail to override the weak definition.
extern const PinMap PinMap_USB_OTG_FS[] = {
  {PA_11, USB_OTG_FS, STM_PIN_DATA(STM_MODE_AF_PP, LL_GPIO_PULL_UP, GPIO_AF10_OTG_FS)},
  {PA_12, USB_OTG_FS, STM_PIN_DATA(STM_MODE_AF_PP, LL_GPIO_PULL_UP, GPIO_AF10_OTG_FS)},
  {NC,    NP,         0}
};

/*
 * 25 MHz crystal.  PLLQ must land on exactly 48 MHz or USB will not enumerate
 * reliably; 25/25 * 192 / 4 is exact.  The LSE is deliberately left off: no
 * RTC is used, and starting it would add a second or more to every boot.
 */
extern "C" void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {};
  RCC_ClkInitTypeDef clk = {};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState       = RCC_HSE_ON;
  osc.PLL.PLLState   = RCC_PLL_ON;
  osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM       = 25;                 // 25 MHz / 25 = 1 MHz
  osc.PLL.PLLN       = 192;                // 1 MHz * 192 = 192 MHz VCO
  osc.PLL.PLLP       = RCC_PLLP_DIV2;      // 96 MHz SYSCLK
  osc.PLL.PLLQ       = 4;                  // 192 / 4 = 48 MHz USB, exact
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) { while (1) { } }

  clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;    // 96 MHz
  clk.APB1CLKDivider = RCC_HCLK_DIV2;      // 48 MHz, under the 50 MHz ceiling
  clk.APB2CLKDivider = RCC_HCLK_DIV1;      // 96 MHz
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) { while (1) { } }
}

// ------------------------------------------------------------- pin map -----

static const uint8_t BIT_SCK_DRIVE = 0;
static const uint8_t BIT_SCK_Z     = 1;
static const uint8_t BIT_SDA_DRIVE = 2;
static const uint8_t BIT_SDA_Z     = 3;
static const uint32_t BUS_MASK     = 0x000Fu;

static const uint8_t  USER_OUT_SHIFT = 0;
static const uint8_t  USER_Z_SHIFT   = 4;
static const uint8_t  USER_IN_SHIFT  = 12;
static const uint8_t  USER_CH_MASK   = (uint8_t)((1u << USER_OUT_CHANNELS) - 1u);
static const uint32_t USER_OUT_MASK  = ((uint32_t)USER_CH_MASK << USER_OUT_SHIFT) |
                                       ((uint32_t)USER_CH_MASK << USER_Z_SHIFT);

static const uint32_t PIN_BUS_INT      = PA4;
static const uint32_t PIN_RESET_TGT_IN = PA5;
static const uint32_t PIN_FORCESERIAL  = PA6;
static const uint32_t PIN_SDA_IN       = PA7;
static const uint32_t PIN_SCL_IN       = PA15;
/*
 * Target reset drive stage: one NXU0101, same shape as every other outbound
 * line.  The data input picks the level, OE picks driven or hi-Z, and V_CC(B)
 * puts that level in the target's own voltage domain for free.
 *
 * This replaced a discrete PMOS/NMOS totem pole and is strictly better: no
 * shoot-through path to design around, no two gate polarities to keep straight,
 * and no need to level shift a PMOS gate up to a target rail above 3.3 V.
 *
 * OE needs an external pull-down.  Between power-on and the first line of
 * setup() every GPIO is hi-Z, and that resistor is what keeps the buffer off
 * so a target is not held in reset while this board boots.
 */
static const uint32_t PIN_RST_DATA = PB8;      // A input, the level to drive
static const uint32_t PIN_RST_OE   = PB9;      // OE, high enables the buffer

#define RST_OE_ON    HIGH
#define RST_OE_OFF   LOW

// Reserved for indicators, not driven while LEDS_WIRED is 0.
static const uint32_t PIN_RESET_LED = PA8;
static const uint32_t PIN_USB_ACT   = PA9;
static const uint32_t PIN_BUS_ACT   = PA10;
static const uint32_t PIN_INT_LED   = PB10;
static const uint32_t PIN_USB_ENUM  = PC13;

#define LED_ASSERT   LOW
#define LED_RELEASE  HIGH

// The only place LED pin I/O happens.  Flip LEDS_WIRED to bring them to life;
// every timer and state flag below runs either way.
static void ledInit(uint32_t pin)
{
#if LEDS_WIRED
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LED_RELEASE);
#else
  (void)pin;
#endif
}

static void ledWrite(uint32_t pin, int level)
{
#if LEDS_WIRED
  digitalWrite(pin, level);
#else
  (void)pin;
  (void)level;
#endif
}

// ================================================ system tick and vtimers ==
/*
 * One hardware timer for the whole firmware.  TIM3 raises a 10 ms update
 * interrupt and everything time-based hangs off the virtual timers below,
 * instead of each feature allocating a timer of its own.
 *
 * TIM3 because TIM10 and TIM11 are already taken by the core's tone and servo
 * support, and TIM2 and TIM5 are the only 32-bit timers on this part, so they
 * are worth keeping free for bus timing later.
 */
#define TICK_MS       10
#define VTIMER_COUNT  10

enum : uint32_t { VT_STOPPED = 0, VT_SINGLE = 1, VT_RELOAD = 2 };

static uint32_t          VTimer_Intervals[VTIMER_COUNT];
static uint32_t          VTimer_Counters[VTIMER_COUNT];
static uint32_t          VTimer_States[VTIMER_COUNT];
static volatile uint32_t VTimer_Triggered[VTIMER_COUNT];

// Slot assignments.  5..9 are unclaimed.
#define VT_USB_ACT     0
#define VT_BUS_ACT     1
#define VT_RESET_PULSE 2
#define VT_HEARTBEAT   3
#define VT_RESET_LED   4

// Intervals in ticks.  Derived from the millisecond figures so changing
// TICK_MS cannot silently rescale them.
#define USB_ACT_TICKS      (MS_USB_ACT     / TICK_MS)   // 500 ms
#define BUS_ACT_TICKS      (MS_BUS_ACT     / TICK_MS)   // 500 ms
#define RESET_PULSE_TICKS  (MS_RESET_PULSE / TICK_MS)   // 100 ms
#define RESET_LED_TICKS    (MS_RESET_LED   / TICK_MS)   // 500 ms

static HardwareTimer *sysTick = nullptr;

static void VTimer_Interval(uint8_t x, uint32_t ticks)
{
  if (x < VTIMER_COUNT) VTimer_Intervals[x] = ticks;
}

/*
 * Starting a timer loads its counter from the interval.  Worth being explicit
 * about, because without it a start would run from whatever the counter last
 * held - usually zero, so the timer would fire on the very next tick.  It also
 * makes "start it again" the natural way to retrigger a one-shot.
 */
// A zero interval is refused rather than armed: it would reach the fire test
// on the very first tick and then raise its flag at the full tick rate.
static void VTimer_StartSingle(uint8_t x)
{
  if (x >= VTIMER_COUNT || VTimer_Intervals[x] == 0) return;
  VTimer_Counters[x] = VTimer_Intervals[x];
  VTimer_States[x]   = VT_SINGLE;
}

static void VTimer_StartReload(uint8_t x)
{
  if (x >= VTIMER_COUNT || VTimer_Intervals[x] == 0) return;
  VTimer_Counters[x] = VTimer_Intervals[x];
  VTimer_States[x]   = VT_RELOAD;
}

static void VTimer_Stop(uint8_t x)
{
  if (x < VTIMER_COUNT) VTimer_States[x] = VT_STOPPED;
}

/*
 * Retrigger a one-shot: reload the counter from the interval and arm it again.
 *
 * Dropping the triggered flag is the part that is easy to leave out and hard to
 * debug.  Without it, an expiry already queued from the previous run gets
 * serviced on the very next idle pass and immediately undoes what the restart
 * just did - so a rapidly retriggered activity LED would flicker off instead of
 * staying lit, and a retriggered pulse would barely appear at all.
 */
static void VTimer_Retrigger(uint8_t x)
{
  if (x >= VTIMER_COUNT) return;
  VTimer_Triggered[x] = 0;
  VTimer_StartSingle(x);
}

/*
 * Lowest useful NVIC priority, so it can never delay USB - the core runs that
 * at preempt priority 1.  Nothing here blocks or touches hardware: it counts
 * down and raises flags, and the idle loop does the actual work.
 */
static void tickIsr(void)
{
  for (uint8_t x = 0; x < VTIMER_COUNT; x++) {
    if (VTimer_States[x] == VT_STOPPED) continue;

    /*
     * Decrement first, then test.  Testing first and decrementing in the else
     * costs an extra tick per period - an interval of 10 would fire after 11
     * ticks, so a "100 ms" pulse would really be 110 ms.  This way an interval
     * of N is exactly N ticks, every time, for every slot.
     */
    if (VTimer_Counters[x] > 0) VTimer_Counters[x]--;

    if (VTimer_Counters[x] == 0) {
      VTimer_Triggered[x] = 1;

      if (VTimer_States[x] == VT_RELOAD) {
        VTimer_Counters[x] = VTimer_Intervals[x];
      } else {
        // A one-shot disarms itself.  Left running with a zero counter it
        // would re-raise the flag on every tick from here on, which is the
        // opposite of one-shot.
        VTimer_States[x] = VT_STOPPED;
      }
    }
  }
}

static void tickBegin(void)
{
  sysTick = new HardwareTimer(TIM3);
  sysTick->setOverflow(1000U / TICK_MS, HERTZ_FORMAT);   // 100 Hz = 10 ms
  sysTick->setInterruptPriority(14, 0);                  // well below USB at 1
  sysTick->attachInterrupt(tickIsr);
  sysTick->resume();
}

#if HEARTBEAT_PC13
static const uint32_t PIN_HEARTBEAT = PC13;   // same pad as PIN_USB_ENUM

// PC13 has no timer alternate function on an F411 - the pad only offers
// RTC/TAMPER - so nothing can drive it in hardware; the idle loop toggles it.
// 100 ticks is one second per toggle, so a 0.5 Hz square wave.
#define HEARTBEAT_TICKS  (1000U / TICK_MS)
#endif

// ------------------------------------------------------------- timing ------

static const uint32_t MS_USB_ACT     = 500;
static const uint32_t MS_BUS_ACT     = 500;
static const uint32_t MS_RESET_LED   = 500;
static const uint32_t MS_RESET_PULSE = 100;
static const uint32_t MS_REENUM      = 200;

// ------------------------------------------------------------- storage -----

/*
 * Name and owner live in RAM, not the emulated EEPROM.  That deliberately
 * trades persistence for cost: the flash emulation on an F4 uses the LAST
 * SECTOR - 128 kB at 0x08060000 - so every save erased 128 kB, stalled the core
 * for one to two seconds, and cost 8 kB of RAM for the shadow buffer.
 *
 * ".noinit" keeps them out of the range the startup code zero-fills, so the
 * strings survive a reset and are lost on a power cycle, which is the intended
 * behaviour.  Cold RAM is random, so a magic word tells the two cases apart.
 *
 * The section is an orphan - the variant linker script does not declare it - so
 * placement is checked against _sbss.._ebss after every build.  If it ever
 * landed inside that range the startup loop would wipe it silently.
 */
#define NOINIT __attribute__((section(".noinit")))

static const uint32_t CFG_MAGIC = 0x424D5035UL;    // "BMP5", bump on layout change

static NOINIT uint32_t cfgMagic;
static NOINIT char     cfgName[NAME_LEN + 1];
static NOINIT char     cfgOwner[OWNER_LEN + 1];

// ------------------------------------------------------------- USB state ---

static char derivedSerial[SERIAL_LEN + 1];   // from the UID, always computed
static char activeSerial[SERIAL_LEN + 1];    // what the host actually sees
static bool forceDefault = false;            // FORCESERIAL was low at reset

static char productStr[sizeof(PRODUCT_BASE) + 1 + NAME_LEN + 1];

static uint8_t  serialDesc[2 + SERIAL_LEN * 2];
static uint16_t serialDescLen = 0;
static uint8_t  productDesc[2 + (sizeof(PRODUCT_BASE) + 1 + NAME_LEN) * 2];
static uint16_t productDescLen = 0;

// ------------------------------------------------------------- state -------

enum ParserMode : uint8_t { MODE_IMMEDIATE, MODE_COMMAND, MODE_INTERACTIVE };
static ParserMode parserMode = MODE_IMMEDIATE;

static bool verboseMode = false;
static bool echoMode    = true;

static uint8_t busShadow = 0;
static uint8_t userOut   = 0;
static uint8_t userZ     = 0;

// The activity and reset indicators run on virtual timers now, so they need no
// millis() deadlines and no "is it currently lit" flags: assert on the event,
// release when the slot expires.
// The reset pulse moved to VT_RESET_PULSE; no millis() state left for it.

static bool resetActiveHigh = false;   // RESET_POL: target's asserted level
static bool intActiveHigh = false;
static volatile bool    intFlag  = false;
static volatile uint8_t intCount = 0;
static volatile bool    resetRequest = false;

static bool    hexPending  = false;
static uint8_t hexHigh     = 0;
static bool    queSkipNext = false;

static char lineBuf[80];
static uint8_t lineLen = 0;

// ------------------------------------------------------------- helpers -----

static char hexDigit(uint8_t v)
{
  v &= 0x0Fu;
  return (char)(v < 10U ? ('0' + v) : ('A' + (v - 10U)));
}

static bool hexVal(char c, uint8_t *out)
{
  if (c >= '0' && c <= '9') { *out = (uint8_t)(c - '0');      return true; }
  if (c >= 'A' && c <= 'F') { *out = (uint8_t)(c - 'A' + 10); return true; }
  return false;
}

static void usbActivity(void)
{
  ledWrite(PIN_USB_ACT, LED_ASSERT);
  VTimer_Retrigger(VT_USB_ACT);
}

static void emit(const char *s)     { Serial.print(s); usbActivity(); }
static void emitChar(char c)        { Serial.write(c); usbActivity(); }
static void emitLine(const char *s) { Serial.print(s); Serial.print("\r\n"); usbActivity(); }

static void replyOk(void) { if (verboseMode) emitLine("OK"); }

// Errors always answer.  A rejected command that returns nothing looks exactly
// like one that worked.
static void replyErr(const char *why) { emit("ERR "); emitLine(why); }

// Shared by both terminal modes so a mistyped command reads the same wherever
// you are, and points at the way out.
static void replyUnknown(void)
{
  emitLine("Unknown Command. Type HELP for command list");
}

static void replyNibble(uint8_t v)
{
  char b[2] = { hexDigit(v), '\0' };
  emitLine(b);
}

static void replyByte(uint8_t v)
{
  char b[3] = { hexDigit((uint8_t)(v >> 4)), hexDigit(v), '\0' };
  emitLine(b);
}

// ==========================================================================
//  Serial number derived from the full 96 bit UID
// ==========================================================================

/*
 * Two CRC32 passes over all three UID words, the second with the words
 * rotated so it is a genuinely independent function of the same input.  Every
 * UID bit reaches both, which is the whole point: WAF_NUM is no longer thrown
 * away, so same-lot different-wafer dice can no longer collide.
 *
 * Forty-eight bits of output.  Birthday bound at ten thousand units is about
 * 2e-7.  Twenty-four characters would make it exactly zero if that is ever
 * wanted; USB permits up to 126 and the twelve character convention is a Mass
 * Storage rule that does not bind a CDC device.
 */
static void deriveSerial(void)
{
  const uint32_t w0 = *(volatile uint32_t *)(UID_BASE + 0U);
  const uint32_t w1 = *(volatile uint32_t *)(UID_BASE + 4U);
  const uint32_t w2 = *(volatile uint32_t *)(UID_BASE + 8U);

  __HAL_RCC_CRC_CLK_ENABLE();

  CRC->CR = CRC_CR_RESET;
  CRC->DR = w0;  CRC->DR = w1;  CRC->DR = w2;
  const uint32_t a = CRC->DR;

  CRC->CR = CRC_CR_RESET;
  CRC->DR = w2;  CRC->DR = w0;  CRC->DR = w1;
  const uint32_t b = CRC->DR;

  for (uint8_t i = 0; i < 8; i++) {
    derivedSerial[i] = hexDigit((uint8_t)(a >> (28 - 4 * i)));
  }
  for (uint8_t i = 0; i < 4; i++) {
    derivedSerial[8 + i] = hexDigit((uint8_t)(b >> (28 - 4 * i)));
  }
  derivedSerial[SERIAL_LEN] = '\0';
}

// ==========================================================================
//  USB descriptors
// ==========================================================================

static uint8_t *serialDescriptorHook(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = serialDescLen;
  return serialDesc;
}

static uint8_t *productDescriptorHook(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = productDescLen;
  return productDesc;
}

/*
 * USBD_GetString does the UTF-16LE conversion and writes the descriptor header,
 * so nothing has to be encoded by hand.  Local buffers are used rather than the
 * core's USBD_StringSerial, which is a fixed 26 bytes.
 */
static void rebuildDescriptors(void)
{
  strncpy(activeSerial, forceDefault ? SERIAL_DEFAULT : derivedSerial,
          sizeof(activeSerial) - 1);
  activeSerial[sizeof(activeSerial) - 1] = '\0';

  /*
   * iProduct always carries a distinguishing suffix, so two probes on one bus
   * are never both plain "BusMaster" in Device Manager.  A user name wins if
   * one is stored; otherwise the serial stands in, which is what a cold start
   * shows because .noinit comes up blank.
   *
   * The suffix uses activeSerial rather than derivedSerial on purpose: that is
   * the value the host also sees as iSerialNumber, so the two descriptors
   * always agree.  With FORCESERIAL asserted both read 0123456789AB.  SERIAL
   * still reports the real derived value either way.
   */
  snprintf(productStr, sizeof productStr, "%s %s",
           PRODUCT_BASE, (cfgName[0] != '\0') ? cfgName : activeSerial);

  USBD_GetString((uint8_t *)activeSerial, serialDesc,  &serialDescLen);
  USBD_GetString((uint8_t *)productStr,   productDesc, &productDescLen);

  USBD_Desc.GetSerialStrDescriptor  = serialDescriptorHook;
  USBD_Desc.GetProductStrDescriptor = productDescriptorHook;
}

/*
 * Deferred to the top of loop() rather than run inline: the command that asks
 * for it is dispatched from inside "while (Serial.available())", and tearing
 * the CDC queue down mid-iteration would read from a freed stack.
 */
static bool usbRestartPending = false;

static void requestUsbRestart(void) { usbRestartPending = true; }

static void usbRestartNow(void)
{
  usbRestartPending = false;
  rebuildDescriptors();
  Serial.end();                   // releases the OTG soft-connect pull-up
  delay(MS_REENUM);
  Serial.begin(115200);
}

// -------------------------------------------------------- config storage ---

static void cfgClearAll(void)
{
  memset(cfgName,  0, sizeof cfgName);
  memset(cfgOwner, 0, sizeof cfgOwner);
}

// Nothing to commit any more - the strings are already where they live.  Kept
// as a call so the command handlers read the same and so there is one obvious
// place to hook real storage when the G431 board gets its FRAM.
static void cfgSave(void)
{
  cfgMagic = CFG_MAGIC;
}

static void cfgLoad(void)
{
  if (cfgMagic == CFG_MAGIC) {
    cfgName[NAME_LEN]   = '\0';   // survived a reset; re-terminate defensively
    cfgOwner[OWNER_LEN] = '\0';
    return;
  }

  cfgClearAll();                  // cold start, the RAM held garbage
  cfgMagic = CFG_MAGIC;
}

static void cfgEraseAll(void)
{
  cfgClearAll();
  cfgMagic = CFG_MAGIC;
}

// ----------------------------------------------------------- bootloader ----

// F4 system memory is 0x1FFF0000.  Cortex-M4 has VTOR, so no SYSCFG remap.
static void jumpToSystemBootloader(void)
{
  const uint32_t sysmem = 0x1FFF0000UL;

  Serial.end();                   // release D+, let the host see the detach
  delay(50);

  __disable_irq();                // quiet while we tear the application down

  HAL_RCC_DeInit();               // clocks back to the reset default
  HAL_DeInit();                   // and every peripheral, USB OTG included

  SysTick->CTRL = 0;
  SysTick->LOAD = 0;
  SysTick->VAL  = 0;

  // Mask and clear every peripheral interrupt.  A leftover pending IRQ would
  // otherwise fire into the loader's vector table before it is ready for it.
  for (uint8_t i = 0; i < 8; i++) {
    NVIC->ICER[i] = 0xFFFFFFFFu;
    NVIC->ICPR[i] = 0xFFFFFFFFu;
  }

  /*
   * Interrupts back ON before the jump, and this line is the whole trick.
   * A jump is not a reset, so PRIMASK stays exactly as we left it - and the ROM
   * loader services USB from an interrupt.  Leave it masked and the device
   * attaches, asserts D+ in hardware, then never answers a setup packet: the
   * host reports "Device Descriptor Request Failed" and the board looks dead.
   */
  __enable_irq();

  SCB->VTOR = sysmem;
  uint32_t sp = *(volatile uint32_t *)sysmem;
  uint32_t pc = *(volatile uint32_t *)(sysmem + 4U);
  __set_MSP(sp);
  ((void (*)(void))pc)();

  while (1) { }
}

// -------------------------------------------------------- io primitives ----

static void busApply(uint8_t nibble)
{
  nibble &= 0x0Fu;
  GPIOA->BSRR = (uint32_t)nibble | (((uint32_t)(~nibble) & BUS_MASK) << 16);
  busShadow = nibble;

  ledWrite(PIN_BUS_ACT, LED_ASSERT);
  VTimer_Retrigger(VT_BUS_ACT);
}

static void busPatch(uint8_t mask, uint8_t value)
{
  busApply((uint8_t)((busShadow & (uint8_t)~mask) | (value & mask)));
}

static void userApply(uint8_t outNib, uint8_t zNib)
{
  userOut = outNib & USER_CH_MASK;
  userZ   = zNib   & USER_CH_MASK;

  uint32_t val = ((uint32_t)userOut << USER_OUT_SHIFT) | ((uint32_t)userZ << USER_Z_SHIFT);
  GPIOB->BSRR = val | (((~val) & USER_OUT_MASK) << 16);
}

static uint8_t userInRead(void)
{
  return (uint8_t)((GPIOB->IDR >> USER_IN_SHIFT) & 0x0Fu);
}

/*
 * Data first, then enable - the same ordering used for the bus bank and the
 * user outputs, so the buffer never briefly drives the previous level on its
 * way to the new one.  Releasing only needs OE; the data pin is then a don't
 * care, which is why an accidental level cannot reach the target.
 */
static void rstDrive(RstDrive s)
{
  if (s == RST_HIZ) {
    digitalWrite(PIN_RST_OE, RST_OE_OFF);
    return;
  }

  digitalWrite(PIN_RST_DATA, (s == RST_DRIVE_HIGH) ? HIGH : LOW);
  digitalWrite(PIN_RST_OE, RST_OE_ON);
}

static void resetPulseStart(void)
{
  // RESET_POL selects which level counts as asserted, since some targets reset
  // high and some low.  Idle is hi-Z, not the inactive level, so a target with
  // its own reset pull-up is left alone.
  rstDrive(resetActiveHigh ? RST_DRIVE_HIGH : RST_DRIVE_LOW);

  VTimer_Retrigger(VT_RESET_PULSE);

  // The indicator window opens when reset is asserted and runs its own, longer
  // slot, so it outlives the 100 ms pulse and stays visible.
  ledWrite(PIN_RESET_LED, LED_ASSERT);
  VTimer_Retrigger(VT_RESET_LED);
}

// ------------------------------------------------------------ interrupts ---

static void isrBusInt(void)
{
  intFlag = true;
  if (intCount < 0xFFu) intCount++;          // hard ceiling, never wraps
  ledWrite(PIN_INT_LED, LED_ASSERT);
}

static void isrResetTarget(void)
{
  resetRequest = true;
}

static void applyIntPolarity(void)
{
  detachInterrupt(digitalPinToInterrupt(PIN_BUS_INT));
  pinMode(PIN_BUS_INT, intActiveHigh ? INPUT_PULLDOWN : INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_BUS_INT), isrBusInt,
                  intActiveHigh ? RISING : FALLING);
}

// ==========================================================================
//  Bus operations - Immediate parser primitives
// ==========================================================================

static void opSdaHiZ(void)
{
  busPatch((uint8_t)((1u << BIT_SDA_DRIVE) | (1u << BIT_SDA_Z)),
           (uint8_t)(1u << BIT_SDA_DRIVE));
}

static void opSdaLow(void)
{
  busPatch((uint8_t)((1u << BIT_SDA_DRIVE) | (1u << BIT_SDA_Z)),
           (uint8_t)(1u << BIT_SDA_Z));
}

static void opSclHiZ(void)
{
  busPatch((uint8_t)((1u << BIT_SCK_DRIVE) | (1u << BIT_SCK_Z)),
           (uint8_t)(1u << BIT_SCK_DRIVE));
}

static void opSclLow(void)
{
  busPatch((uint8_t)((1u << BIT_SCK_DRIVE) | (1u << BIT_SCK_Z)),
           (uint8_t)(1u << BIT_SCK_Z));
}

// 'K' samples SCL.  SDA has no single-bit letter, because '?' is now
// exclusively the eight-bit read; use ":SDAIN" or assign a spare letter.
static void opSampleScl(void) { emitChar(digitalRead(PIN_SCL_IN) ? '1' : '0'); }

// ---- awaiting algorithms ---------------------------------------------------
static void opStart(void)       { /* S  - start condition            */ }
static void opStop(void)        { /* P  - stop condition             */ }
static void opAck(void)         { /* G  - give acknowledge           */ }
static void opQueryAck(void)    { /* Q  - query acknowledge          */ }
static void opRepeatStart(void) { /* R  - repeated start             */ }
static void opClearBus(void)    { /* *  - stuck bus recovery pattern */ }

static void opWriteByte(uint8_t v) { (void)v; }
static void opReadByte(void)       { }

// ==========================================================================
//  CommandParser
// ==========================================================================

// The two terminal modes can switch straight into each other, so each one has
// to reach the other's entry point.  Declared here rather than relying on the
// prototypes Arduino generates, which it does not emit for static functions.
static void enterCommand(void);
static void enterInteractive(void);

static void cmdOutChannel(uint8_t ch, const char *arg)
{
  if (ch >= USER_OUT_CHANNELS)                          { replyErr("channel"); return; }
  if (arg == NULL || arg[0] == '\0' || arg[1] != '\0')  { replyErr("arg");     return; }

  uint32_t dataBit = 1UL << (USER_OUT_SHIFT + ch);
  uint32_t zBit    = 1UL << (USER_Z_SHIFT   + ch);

  switch (arg[0]) {
    case '1':
      GPIOB->BSRR = dataBit;                 // data first
      GPIOB->BSRR = zBit;                    // then enable
      userOut |= (uint8_t)(1u << ch);
      userZ   |= (uint8_t)(1u << ch);
      break;
    case '0':
      GPIOB->BSRR = dataBit << 16;
      GPIOB->BSRR = zBit;
      userOut &= (uint8_t)~(1u << ch);
      userZ   |= (uint8_t)(1u << ch);
      break;
    case 'Z':
      GPIOB->BSRR = zBit << 16;              // release, data untouched
      userZ &= (uint8_t)~(1u << ch);
      break;
    default:
      replyErr("arg");
      return;
  }
  replyOk();
}

static void cmdUserIn(const char *arg)
{
  uint8_t nib = userInRead();

  if (arg == NULL) { replyNibble(nib); return; }
  if (arg[1] != '\0' || arg[0] < '1' || arg[0] > '4') { replyErr("channel"); return; }

  replyNibble((uint8_t)((nib >> (arg[0] - '1')) & 1u));
}

static void emitStored(const char *s, uint8_t len)
{
  char buf[OWNER_LEN + 1];
  uint8_t n = 0;
  while (n < len && s[n] != '\0') { buf[n] = s[n]; n++; }
  buf[n] = '\0';
  emitLine(buf);
}

static bool storedIsBlank(const char *s, uint8_t len)
{
  for (uint8_t i = 0; i < len; i++) {
    if (s[i] != '\0') return false;
  }
  return true;
}

static void cmdSetName(const char *arg)
{
  if (arg == NULL) { replyErr("arg"); return; }
  if (strlen(arg) > NAME_LEN) { replyErr("length"); return; }

  memset(cfgName, 0, sizeof cfgName);
  strncpy(cfgName, arg, NAME_LEN);
  cfgSave();
  replyOk();
  requestUsbRestart();                       // iProduct changed
}

// Clears the stored name so iProduct falls back to the serial.  Exists mainly
// to make that fallback testable without a power cycle.
static void cmdNoName(void)
{
  memset(cfgName, 0, sizeof cfgName);
  cfgSave();
  replyOk();
  requestUsbRestart();                       // iProduct changed
}

static void cmdSetOwner(const char *arg)
{
  if (arg == NULL) { replyErr("arg"); return; }

  // Write once.  A second attempt is ignored in silence, by design.
  if (!storedIsBlank(cfgOwner, OWNER_LEN)) return;
  if (strlen(arg) > OWNER_LEN) { replyErr("length"); return; }

  memset(cfgOwner, 0, sizeof cfgOwner);
  strncpy(cfgOwner, arg, OWNER_LEN);
  cfgSave();
  replyOk();
}

static void cmdIdn(void)
{
  char buf[64];
  snprintf(buf, sizeof buf, "Busmaster Probe - HW %s FW %s", HW_REV, FW_REV);
  emitLine(buf);
}

/*
 * Sent in groups rather than one string so the source stays readable and each
 * block matches a section of the dispatcher below.  <h> is a single hex digit.
 */
static void cmdHelp(void)
{
  emit(
    "--- general ------------------------------------------------\r\n"
    "IDN                  identity string\r\n"
    "HELP                 this list\r\n"
    "~                    switch to the interactive parser\r\n"
    "<ESC>                abort the line, back to the prompt\r\n"
    "EXIT  or  #          leave, back to Immediate mode\r\n"
    "VERBOSE / SILENT     OK replies on or off\r\n"
    "ECHO ON | OFF        character echo, default ON\r\n");
  emit(
    "--- bus ----------------------------------------------------\r\n"
    "BUS <h>              write the bus bank, one atomic store\r\n"
    "BUS                  read the bank back\r\n"
    "SDAIN / SCLIN        sample the bus inputs, 0 or 1\r\n");
  emit(
    "--- user I/O -----------------------------------------------\r\n"
    "OUT <h>              all four USER_OUT in one store\r\n"
    "OUTZ <h>             all four USER_OUT_Z in one store\r\n"
    "OUT1..OUT4 1 | 0 | Z one channel: high, low, or release\r\n"
    "USERIN               read all four inputs, one hex digit\r\n"
    "USERIN <1-4>         read one input, 0 or 1\r\n");
  emit(
    "--- interrupt ----------------------------------------------\r\n"
    "!                    interrupt flag, clears flag and LED\r\n"
    "INTCOUNT             edge count, clears it, saturates at FF\r\n"
    "INTPOL 1 | 0         1 active high, 0 active low\r\n");
  emit(
    "--- target reset -------------------------------------------\r\n"
    "RESET_POL 1 | 0      which level asserts the target\r\n"
    "RESET_TARGET         assert for 100 ms, then hi-Z\r\n"
    "RESET_DRIVE H | L | Z  drive the reset line by hand\r\n");
  emit(
    "--- identity and storage -----------------------------------\r\n"
    "SERIAL               UID derived serial, ignores FORCESERIAL\r\n"
    "NAME                 stored device name\r\n"
    "SETNAME <20 chars>   set it; device re-enumerates\r\n"
    "NONAME               clear it; iProduct falls back to the serial\r\n"
    "OWNER                stored owner string\r\n"
    "SETOWNER <40 chars>  set it once, only while blank\r\n"
    "BOOTLOADER           jump to the ROM DFU loader\r\n");
}

static void runCommand(char *line)
{
  while (*line == ' ' || *line == '\t') line++;

  size_t n = strlen(line);
  while (n > 0 && (line[n - 1] == ' ' || line[n - 1] == '\t')) line[--n] = '\0';
  if (n == 0) return;

  /*
   * Split at the first blank only.  argRaw keeps the remainder exactly as
   * typed, so SETNAME and SETOWNER can store mixed case and embedded spaces;
   * everything else uses arg, the uppercased blank-stripped copy.
   */
  char *argRaw = NULL;
  char *sp = strchr(line, ' ');
  if (sp != NULL) {
    *sp = '\0';
    argRaw = sp + 1;
    while (*argRaw == ' ' || *argRaw == '\t') argRaw++;
    if (*argRaw == '\0') argRaw = NULL;
  }

  for (char *p = line; *p; p++) {
    if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 'a' + 'A');
  }

  char argBuf[24];
  char *arg = NULL;
  if (argRaw != NULL) {
    uint8_t w = 0;
    for (const char *r = argRaw; *r != '\0' && w < sizeof(argBuf) - 1; r++) {
      if (*r == ' ' || *r == '\t') continue;
      argBuf[w++] = (*r >= 'a' && *r <= 'z') ? (char)(*r - 'a' + 'A') : *r;
    }
    argBuf[w] = '\0';
    if (w > 0) arg = argBuf;
  }

  // Hidden.  Answers nothing.  Checked before '#' so the shared character
  // cannot shadow it.
  if (strcmp(line, "!@#$%^&") == 0) {
    cfgEraseAll();
    return;
  }

  // Both drop to Immediate.  EXIT reads better at a terminal, '#' is shorter
  // and is what the terminal script sends when it closes.
  if (strcmp(line, "#") == 0 || strcmp(line, "EXIT") == 0) {
    parserMode = MODE_IMMEDIATE;
    return;
  }

  // Straight across to the other terminal mode.  Matched as a whole line, not
  // as a bare character, so a '~' inside a SETNAME string stays just text.
  if (strcmp(line, "~") == 0) {
    enterInteractive();
    return;
  }

  if (strcmp(line, "!") == 0) {
    bool f = intFlag;
    intFlag = false;
    ledWrite(PIN_INT_LED, LED_RELEASE);
    replyNibble(f ? 1u : 0u);                // count deliberately untouched

  } else if (strcmp(line, "INTCOUNT") == 0) {
    noInterrupts();
    uint8_t c = intCount;
    intCount = 0;
    interrupts();
    replyByte(c);

  } else if (strcmp(line, "INTPOL") == 0) {
    if (arg == NULL || arg[1] != '\0' || (arg[0] != '0' && arg[0] != '1')) {
      replyErr("arg");
      return;
    }
    intActiveHigh = (arg[0] == '1');
    applyIntPolarity();
    replyOk();

  } else if (strcmp(line, "IDN") == 0) {
    cmdIdn();

  } else if (strcmp(line, "HELP") == 0) {
    cmdHelp();

  } else if (strcmp(line, "VERBOSE") == 0) {
    verboseMode = true;
    replyOk();

  } else if (strcmp(line, "SILENT") == 0) {
    verboseMode = false;
    replyOk();

  } else if (strcmp(line, "BOOTLOADER") == 0) {
    jumpToSystemBootloader();

  } else if (strcmp(line, "RESET_TARGET") == 0) {
    resetPulseStart();
    replyOk();

  } else if (strcmp(line, "SDAIN") == 0) {
    replyNibble(digitalRead(PIN_SDA_IN) ? 1u : 0u);

  } else if (strcmp(line, "SCLIN") == 0) {
    replyNibble(digitalRead(PIN_SCL_IN) ? 1u : 0u);

  } else if (strcmp(line, "USERIN") == 0) {
    cmdUserIn(arg);

  // No command sets the serial, so the '?' earned nothing; the older "SERIAL?"
  // spelling still parses.  Always the derived value, never the forced
  // default, so board test can read the real identity.
  } else if (strcmp(line, "SERIAL") == 0 || strcmp(line, "SERIAL?") == 0) {
    emitLine(derivedSerial);

  } else if (strcmp(line, "NAME") == 0) {
    emitStored(cfgName, NAME_LEN);

  } else if (strcmp(line, "OWNER") == 0 || strcmp(line, "OWNER?") == 0) {
    emitStored(cfgOwner, OWNER_LEN);

  } else if (strcmp(line, "SETNAME") == 0) {
    cmdSetName(argRaw);                      // verbatim, case and spaces kept

  } else if (strcmp(line, "NONAME") == 0) {
    cmdNoName();

  } else if (strcmp(line, "SETOWNER") == 0) {
    cmdSetOwner(argRaw);

  } else if (strcmp(line, "BUS") == 0) {
    if (arg == NULL) { replyNibble(busShadow); return; }
    uint8_t v;
    if (arg[1] != '\0' || !hexVal(arg[0], &v)) { replyErr("value"); return; }
    busApply(v);
    replyOk();

  } else if (strcmp(line, "OUT") == 0) {
    uint8_t v;
    if (arg == NULL || arg[1] != '\0' || !hexVal(arg[0], &v)) { replyErr("value"); return; }
    userApply(v, userZ);
    replyOk();

  } else if (strcmp(line, "OUTZ") == 0) {
    uint8_t v;
    if (arg == NULL || arg[1] != '\0' || !hexVal(arg[0], &v)) { replyErr("value"); return; }
    userApply(userOut, v);
    replyOk();

  } else if (strcmp(line, "OUT1") == 0) { cmdOutChannel(0, arg);
  } else if (strcmp(line, "OUT2") == 0) { cmdOutChannel(1, arg);
  } else if (strcmp(line, "OUT3") == 0) { cmdOutChannel(2, arg);
  } else if (strcmp(line, "OUT4") == 0) { cmdOutChannel(3, arg);

  } else if (strcmp(line, "ECHO") == 0) {
    if (arg == NULL) { replyErr("arg"); return; }
    if      (strcmp(arg, "ON")  == 0) echoMode = true;
    else if (strcmp(arg, "OFF") == 0) echoMode = false;
    else { replyErr("arg"); return; }
    replyOk();

  } else if (strcmp(line, "RESET_DRIVE") == 0) {
    if (arg == NULL || arg[1] != '\0') { replyErr("arg"); return; }
    RstDrive d;
    if      (arg[0] == 'H') d = RST_DRIVE_HIGH;
    else if (arg[0] == 'L') d = RST_DRIVE_LOW;
    else if (arg[0] == 'Z') d = RST_HIZ;
    else { replyErr("arg"); return; }
    // Manual control beats a running pulse.  Disarm and drop any flag, or an
    // expiry already queued would release the line straight back to hi-Z.
    VTimer_Stop(VT_RESET_PULSE);
    VTimer_Triggered[VT_RESET_PULSE] = 0;
    rstDrive(d);
    replyOk();

  } else if (strcmp(line, "RESET_POL") == 0) {
    if (arg == NULL || arg[1] != '\0' || (arg[0] != '0' && arg[0] != '1')) {
      replyErr("arg");
      return;
    }
    resetActiveHigh = (arg[0] == '1');       // selects which half asserts
    replyOk();

  } else {
    replyUnknown();
  }
}

// ==========================================================================
//  InteractiveParser
// ==========================================================================

static void prompt(void) { emit(">"); }

static void enterInteractive(void)
{
  parserMode = MODE_INTERACTIVE;
  lineLen = 0;
  emitLine("---=== Interactive Parser ===---");
  prompt();
}

/*
 * Argument syntax for W, R and S is left blank on purpose: the transfer
 * algorithms are not specified yet, so inventing a format here would only
 * document something that has to change.
 */
static void interactiveHelp(void)
{
  emit(
    "W    write a stream of bytes                  (not implemented)\r\n"
    "R    read a stream of bytes                   (not implemented)\r\n"
    "S    read with subaddress: write, restart,\r\n"
    "     read, no stop in between                 (not implemented)\r\n"
    "HELP this list\r\n"
    ":    switch to the command parser\r\n"
    "<ESC> abort the line, back to the prompt\r\n"
    "EXIT or #  leave, back to Immediate mode\r\n");
}

static void runInteractive(char *line)
{
  while (*line == ' ' || *line == '\t') line++;
  for (char *p = line; *p; p++) {
    if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 'a' + 'A');
  }

  if (line[0] == '\0') return;

  if (strcmp(line, "#") == 0 || strcmp(line, "EXIT") == 0) {
    parserMode = MODE_IMMEDIATE;
    return;
  }
  if (strcmp(line, ":") == 0) {
    enterCommand();
    return;
  }
  if (strcmp(line, "HELP") == 0) {
    interactiveHelp();
    return;
  }

  switch (line[0]) {
    case 'W': emitLine("W NYI"); break;      // write a stream of bytes
    case 'R': emitLine("R NYI"); break;      // read a stream of bytes
    case 'S': emitLine("S NYI"); break;      // write, restart, read, no stop
    default:  replyUnknown();    break;
  }
}

// ==========================================================================
//  ImmediateParser
// ==========================================================================

static void enterCommand(void)
{
  parserMode = MODE_COMMAND;
  lineLen = 0;
  emitLine("---=== Command Parser ===---");
  prompt();
}

static void immediateFresh(char c)
{
  uint8_t v;
  if (hexVal(c, &v)) { hexHigh = v; hexPending = true; return; }

  // Fire on the first '?' and arm the swallow for its partner, so a '?' at the
  // end of a stream completes instead of sitting pending.
  if (c == '?') { opReadByte(); queSkipNext = true; return; }

  switch (c) {
    case '-': opSdaHiZ();      break;
    case '_': opSdaLow();      break;
    case 'H': opSclHiZ();      break;
    case 'L': opSclLow();      break;
    case 'K': opSampleScl();   break;
    case '*': opClearBus();    break;
    case 'S': opStart();       break;
    case 'P': opStop();        break;
    case 'G': opAck();         break;
    case 'Q': opQueryAck();    break;
    case 'R': opRepeatStart(); break;
    default:  break;                         // undefined, silently dropped
  }
}

static void immediateChar(char c)
{
  if (queSkipNext) {
    queSkipNext = false;
    if (c == '?') return;                    // the partner, discarded
  }

  if (hexPending) {
    uint8_t v;
    if (hexVal(c, &v)) {
      hexPending = false;
      opWriteByte((uint8_t)((hexHigh << 4) | v));
      return;
    }
    hexPending = false;                      // half a field, abandoned
  }

  if (c == ':') { enterCommand();     return; }
  if (c == '~') { enterInteractive(); return; }

  immediateFresh(c);
}

// ==========================================================================
//  Mode dispatch
// ==========================================================================

static void feedChar(char c)
{
  usbActivity();

  /*
   * ESC aborts whatever is half-typed, from any mode, and is never echoed.
   * The point of it is to take control of a device in an unknown state, so the
   * answer has to stand alone rather than arrive mixed into the junk that
   * caused the problem.  Both terminal modes say so and reprint the prompt;
   * Immediate has nothing to show, so it just drops the pending nibble and the
   * '?' pairing and stays quiet.
   */
  if (c == 0x1B) {
    lineLen     = 0;
    hexPending  = false;
    queSkipNext = false;

    if (parserMode == MODE_COMMAND || parserMode == MODE_INTERACTIVE) {
      emitLine("-ABORT-");
      prompt();
    }
    return;
  }

  if (echoMode) {
    if (c == '\r') emit("\r\n");
    else if (c != '\n') emitChar(c);
  }

  switch (parserMode) {

    case MODE_COMMAND:
      if (c == '\n') break;
      if (c == '\r') {
        lineBuf[lineLen] = '\0';
        lineLen = 0;
        runCommand(lineBuf);
        if (parserMode == MODE_COMMAND) prompt();
      } else if (lineLen < sizeof(lineBuf) - 1) {
        lineBuf[lineLen++] = c;
      } else {
        lineLen = 0;
        replyErr("overflow");
        prompt();
      }
      break;

    case MODE_INTERACTIVE:
      if (c == '\n' || c == '~') break;      // '~' is not valid here
      if (c == '\r') {
        lineBuf[lineLen] = '\0';
        lineLen = 0;
        runInteractive(lineBuf);
        if (parserMode == MODE_INTERACTIVE) prompt();
      } else if (lineLen < sizeof(lineBuf) - 1) {
        lineBuf[lineLen++] = c;
      } else {
        lineLen = 0;
        emitLine("overflow");
        prompt();
      }
      break;

    case MODE_IMMEDIATE:
    default:
      if (c == '\r' || c == '\n') break;     // no terminator in this mode
      immediateChar(c);
      break;
  }
}

// ------------------------------------------------------------ housekeeping --

/*
 * One place where expired virtual timers get acted on.  The ISR only ever sets
 * a flag, so everything here runs at normal priority and may take as long as it
 * likes.  Add a slot, add a clause.
 */
static void serviceVTimers(void)
{
  // VT_USB_ACT - one shot, 500 ms, retriggered by every byte in or out of the
  // CDC port.  Expiry means the link has been quiet for the whole window, so
  // the USB activity indicator goes out.
  if (VTimer_Triggered[VT_USB_ACT]) {
    VTimer_Triggered[VT_USB_ACT] = 0;
    ledWrite(PIN_USB_ACT, LED_RELEASE);
  }

  // VT_BUS_ACT - one shot, 500 ms, retriggered by every write to the bus bank.
  // Expiry means nothing has touched SCK or SDA for the whole window, so the
  // bus activity indicator goes out.
  if (VTimer_Triggered[VT_BUS_ACT]) {
    VTimer_Triggered[VT_BUS_ACT] = 0;
    ledWrite(PIN_BUS_ACT, LED_RELEASE);
  }

  // VT_RESET_PULSE - one shot, 100 ms, started when the target reset is
  // asserted.  Expiry ends the pulse and returns the line to hi-Z; it is never
  // parked on a level, so a target with its own reset pull-up is left alone.
  if (VTimer_Triggered[VT_RESET_PULSE]) {
    VTimer_Triggered[VT_RESET_PULSE] = 0;
    rstDrive(RST_HIZ);
  }

  // VT_RESET_LED - one shot, 500 ms, started alongside the reset pulse.  It is
  // deliberately longer than the pulse so a 100 ms reset stays visible; expiry
  // just puts the indicator out.
  if (VTimer_Triggered[VT_RESET_LED]) {
    VTimer_Triggered[VT_RESET_LED] = 0;
    ledWrite(PIN_RESET_LED, LED_RELEASE);
  }

#if HEARTBEAT_PC13
  // VT_HEARTBEAT - auto reload, 1 s.  Every expiry toggles PC13, so the LED
  // shows a 0.5 Hz square wave and proves the tick and the idle loop are both
  // still running.
  if (VTimer_Triggered[VT_HEARTBEAT]) {
    VTimer_Triggered[VT_HEARTBEAT] = 0;
    digitalToggle(PIN_HEARTBEAT);
  }
#endif
}

/*
 * Not a timer at all: USB_ENUMERATED simply mirrors the device state, so it is
 * polled rather than scheduled.  This is all that is left of the old millis()
 * housekeeping - every actual deadline now lives in a virtual timer slot.
 */
static void serviceEnumLed(void)
{
  ledWrite(PIN_USB_ENUM,
           (hUSBD_Device_CDC.dev_state == USBD_STATE_CONFIGURED)
             ? LED_ASSERT : LED_RELEASE);
}

// --------------------------------------------------------------------- main --

void setup()
{
  // Bus bank into a known state before anything else can drive it.
  pinMode(PA0, OUTPUT); pinMode(PA1, OUTPUT);
  pinMode(PA2, OUTPUT); pinMode(PA3, OUTPUT);
  GPIOA->BSRR = BUS_MASK << 16;

  // User outputs: only the wired channels are claimed.
  for (uint8_t ch = 0; ch < USER_OUT_CHANNELS; ch++) {
    pinMode(PB0 + ch, OUTPUT);               // USER_OUTn   at shift 0
    pinMode(PB4 + ch, OUTPUT);               // USER_OUTn_Z at shift 4
  }
  GPIOB->BSRR = USER_OUT_MASK << 16;

  /*
   * Every input below is fed by an NXU level translator whose output is
   * high-impedance while its own supplies come up, and again any time its OE is
   * deasserted.  A bare INPUT would leave these pins floating through that
   * window: oscillating CMOS inputs, shoot-through current, garbage reads, and
   * on BUS_INT a stream of phantom edges.  The internal pull-up only has to win
   * against a hi-Z driver, so ~40 kohm is ample.
   */
  pinMode(PB12, INPUT_PULLUP); pinMode(PB13, INPUT_PULLUP);
  pinMode(PB14, INPUT_PULLUP); pinMode(PB15, INPUT_PULLUP);

  pinMode(PIN_SDA_IN,       INPUT_PULLUP);
  pinMode(PIN_SCL_IN,       INPUT_PULLUP);
  pinMode(PIN_RESET_TGT_IN, INPUT_PULLUP);

  // Sampled once, before the descriptors are built.  Testpoint driven low by
  // the bed of nails during board test and flashing.
  pinMode(PIN_FORCESERIAL, INPUT_PULLUP);
  delay(5);                                  // let the pull-up settle
  forceDefault = (digitalRead(PIN_FORCESERIAL) == LOW);

  // OE off before data, so the buffer is never enabled onto an undefined level.
  pinMode(PIN_RST_OE,   OUTPUT); digitalWrite(PIN_RST_OE,   RST_OE_OFF);
  pinMode(PIN_RST_DATA, OUTPUT); digitalWrite(PIN_RST_DATA, LOW);

  ledInit(PIN_RESET_LED);
  ledInit(PIN_USB_ACT);
  ledInit(PIN_BUS_ACT);
  ledInit(PIN_INT_LED);
  ledInit(PIN_USB_ENUM);

  // Every slot needs its interval before anything tries to arm it: Start
  // refuses a zero interval, so an unset slot would leave its indicator latched
  // on with nothing ever scheduled to release it.
  tickBegin();                    // the one hardware timer, 10 ms
  VTimer_Interval(VT_USB_ACT,     USB_ACT_TICKS);
  VTimer_Interval(VT_BUS_ACT,     BUS_ACT_TICKS);
  VTimer_Interval(VT_RESET_PULSE, RESET_PULSE_TICKS);
  VTimer_Interval(VT_RESET_LED,   RESET_LED_TICKS);

#if HEARTBEAT_PC13
  pinMode(PIN_HEARTBEAT, OUTPUT);
  digitalWrite(PIN_HEARTBEAT, HIGH);          // active low, so start dark
  VTimer_Interval(VT_HEARTBEAT, HEARTBEAT_TICKS);
  VTimer_StartReload(VT_HEARTBEAT);
#endif

  applyIntPolarity();
  attachInterrupt(digitalPinToInterrupt(PIN_RESET_TGT_IN), isrResetTarget, FALLING);

  // Order matters: the descriptor pointers must be swapped before CDC_init(),
  // and Serial.begin() is what triggers that.
  deriveSerial();
  cfgLoad();
  rebuildDescriptors();
  Serial.begin(115200);

  parserMode = MODE_IMMEDIATE;
}

void loop()
{
  // Before touching the CDC queue, not during.
  if (usbRestartPending) {
    usbRestartNow();
    return;
  }

  while (Serial.available()) {
    feedChar((char)Serial.read());
    if (usbRestartPending) break;            // stop reading a doomed queue
  }

  if (resetRequest) {
    resetRequest = false;
    resetPulseStart();
  }

  serviceVTimers();
  serviceEnumLed();
}
