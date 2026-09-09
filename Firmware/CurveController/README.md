# CurveController

Controller firmware for the CT9084 curve tracer.

**Target:** STM32G474, LQFP64, on our own board. Arduino / STM32duino.

## What is here

- USB CDC device, `iProduct` = **CT9084**, serial derived from the die UID
- Command parser: `:IDN`, `:HELP`, `:BOOTLOADER`
- The sweep engine: two DACs and a 5-pin output block, all DMA fed, 720 Hz frame
- A/B/alternate channel selection, switched in the retrace off the Y DMA
- Table maths and the control table, in plain C with no hardware in it
- Rotary encoder with hardware debounce and proportional speed, plus I2C

## Build

Arduino IDE — open `CurveController.ino` and set:

| Menu | Setting |
| --- | --- |
| Board | Generic STM32G4 series |
| Board part number | Generic G474RETx |
| USB support | CDC (generic 'Serial' supersede U(S)ART) |
| Upload method | STM32CubeProgrammer (SWD) |

The generic part entry, not a Nucleo — this is our own board.

```bash
"/c/Program Files/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe" compile --fqbn "STMicroelectronics:stm32:GenG4:pnum=GENERIC_G474RETX,usb=CDCgen" CurveController
```

Last verified against STM32duino core 3.0.0: clean, no warnings at
`--warnings all`. 44888 bytes flash (8%), 7456 bytes RAM (5%).

## Files

```
CurveController.ino   clocks, parser, command table, control defaults
Helpers.c / .h        table maths and the control table. Plain C, no hardware.
tables.h              XDAC / HSIO / YDAC and the HSIO encoding
controls.h            control row layout, row names, options
sweep_engine.*        TIM6/TIM7, both DACs, the HSIO block, the fault path
frontpanel.*          encoder, encoder button, I2C key bus
usb_identity.*        iProduct and the UID-derived serial
bootloader.*          jump to the ROM DFU loader
attic/lcd40x2.*       parked, not built
```

## Commands

Line based, `CR` or `LF` terminates. Commands start with `:` and are folded to
upper case, so `:idn` works. Backspace and DEL edit the line. Over-long lines
are consumed to the terminator and rejected rather than silently truncated.

| Command | Effect |
| --- | --- |
| `:IDN` | `CT9084 - HW 0001 FW 0002` |
| `:HELP` | Lists every command with its description |
| `:BOOTLOADER` | Jump to the ROM DFU loader at `0x1FFF0000` |

`:HELP` is generated from the command table, not written out by hand. Each row
of `kCommands[]` carries its own help string, so adding a command adds its help
line in the same edit and the two cannot drift. This is a deliberate departure
from the reference firmware, where the help block was separate and went stale.

## Pin map

All in `board_pins.h`; no other file names a pin. **Provisional** — chosen here,
not read off a netlist.

| Function | Pin | Notes |
| --- | --- | --- |
| HSIO bit 0, MARKER_POS | PB0 | |
| HSIO bit 1, MARKER_NEG | PB1 | |
| HSIO bit 2, BLANKING | PB2 | |
| HSIO bits 3-4, spare | PB3, PB4 | JTDO / NJTRST, free under SWD |
| Drive_Relay_A / _B | PB5, PB6 | optoMOS channel select, one BSRR store |
| X DAC | PA4 | DAC1_OUT1 |
| Y DAC | PA5 | DAC1_OUT2 |
| Current sense | PA0 | ADC2_IN1 |
| Encoder A / B | PA6, PA7 | TIM3_CH1/CH2, AF2 |
| Encoder button | PA8 | active low |
| I2C1 SCL / SDA | PB8, PB9 | AF4 |
| I2C key interrupt | PB10 | active low |
| USB, SWD | PA11/PA12, PA13/PA14 | reserved |

The HSIO five are the one group that is not free to move: they must share a
bank and sit at bit 0, because the DMA writes them as one BSRR store and a
shift of zero lets the table word go straight to the register.

Every mapping above was checked against the variant's own `PeripheralPins.c`
rather than from memory.

## Tables

`XDAC[272]`, `HSIO[272]`, `YDAC[YDAC_STEPS]`, all `uint16_t`, all zeroed by
`Tables_Init()`. 272 is 256 live sweep points plus a 16-point retrace.

### The HSIO encoding — read this one

An HSIO entry is **not a level**. It is a pair of masks: which pins this step
sets (bits 0-7) and which it clears (bits 8-15). A pin named in neither is left
alone.

That is the only encoding that satisfies all three things the spec asks for at
once: one atomic operation per step (BSRR takes a set half and a clear half),
only bit-set and bit-clear operations, and OR-ing with the actual output
register rather than overwriting it.

The third is load bearing for the fault path. When over-current asserts BLANKING
mid-sweep it has to hold until index 271 clears it — and it does, precisely
because indices 0-255 mention bit 2 in neither mask. Had the table held levels,
the very next DMA beat would have driven blanking back low and the fault would
have blinked instead of held.

**This is the biggest interpretation call in the change.** If you meant a plain
level table, say so and the fault latch needs a different mechanism.

### Helpers

- `Change_X_Sweep(endpoint)` — `XDAC[i] = i * endpoint / 255` for 0-255, so
  `XDAC[0]` is 0 and `XDAC[255]` is exactly `endpoint`. Divides by 255, not 256,
  or the last point would land one step short. Indices 256-271 are forced back
  to zero on every call.
- `Change_Y_Sweep(endpoint)` — `YDAC[i] = i * endpoint / (YDAC_STEPS-1)`, so
  `YDAC[0]` is 0 and `YDAC[YDAC_STEPS-1]` is `endpoint`. Not a fixed divide by 7:
  at 6 steps that would put the endpoint on an index the sweep never visits.
- `Change_X_Marker(location)` — sets bit 0 at `location`, clears it at `+2`, sets
  bit 1 at `+3`, clears it at `+5`; sets bit 2 across 256-270 and clears it at
  271. Pure bit-set and bit-clear; nothing else is touched.

Both products are computed in 32 bits — a 12-bit endpoint times 255 is 20 bits,
well past `uint16_t`.

**One consequence worth knowing:** because `Change_X_Marker` only ever adds
set/clear actions, moving the marker does not remove the old one. Written that
way because the spec is explicit that no other position may be altered, so the
caller owns the erase — `serviceControls()` in the sketch zeroes `HSIO` before
re-running it.

## The sweep engine

```
TIM6 update ---+--> DAC1_CH1 req --> DMA1_CH2: XDAC_shadow -> DAC1 DHR12R1
               +--> TIM6_UP req   --> DMA1_CH1: HSIO_shadow -> GPIOB BSRR
               +--> ADC2 trigger  --> per-beat interrupt, fault checks

TIM7 update ------> DAC1_CH2 req --> DMA1_CH3: YDAC       -> DAC1 DHR12R2
```

The X DAC and the HSIO block are fed from the same TIM6 update event, so a table
index reaches the DAC and the pins in the same beat. They are separate DMA
channels because they differ in width and destination; the atomicity that
matters is *within* the HSIO write, and that is one 32-bit BSRR store.

TIM7 runs at exactly 1/272 of TIM6 off the same clock, so Y advances once per X
sweep. Two timers on one clock with proportional periods cannot drift; they can
only start a couple of cycles out of phase, which is what the back-to-back `CEN`
writes cost. TIM7's period needs the 272 in the prescaler, not ARR — ARR is 16
bits and the product is about 283000.

### Timing

The picture is built from the inside out:

```
272 beats           one X sweep                    a frame
YDAC_STEPS frames   one pass down the YDAC table   a field
2 fields            one complete picture
```

The channel is chosen once per field, so in alternate mode a given curve is only
refreshed once per *picture*. That is why the picture rate is the thing pinned at
50/60 Hz — pin the field rate instead and the two channels flicker against each
other. In A or B mode the two fields are identical, so it degenerates to drawing
the same thing twice and both modes take the same time.

```
frame rate = 2 x SCREEN_REFRESH_HZ x YDAC_STEPS
```

Both inputs are compile-time. `YDAC_STEPS` is in `tables.h`, `SCREEN_REFRESH_HZ`
in `sweep_engine.h`. Neither moves at runtime — the step count *cannot*, because
the X sweep rate is derived from it.

**Configured: 60 Hz refresh, 6 steps → 720 Hz frame.**

| | |
| --- | --- |
| Beat | 195.85 kHz, 5.106 µs — TIM6 PSC 0, ARR 867 |
| Frame | 720.046 Hz (+0.0064%) |
| Field | 120.008 Hz — TIM7 PSC 271, ARR 867 |
| Picture | 60.004 Hz |
| ALT toggle period | 8.33 ms |
| Retrace window | 81.7 µs |
| Per-beat ISR | ~12.7% of core |

Of the four sensible combinations this is both the most accurate and the
cheapest, and 60 Hz has more flicker margin than 50 on a short-persistence
phosphor:

| refresh | steps | frame | ticks | actual | error | beat | ISR |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 50 | 6 | 600 | 1042 | 599.808 | −0.032% | 163.1 kHz | 10.6% |
| 50 | 8 | 800 | 781 | 800.256 | +0.032% | 217.7 kHz | 14.1% |
| **60** | **6** | **720** | **868** | **720.046** | **+0.006%** | **195.9 kHz** | **12.7%** |
| 60 | 8 | 960 | 651 | 960.061 | +0.006% | 261.1 kHz | 16.9% |

Exact rates are constrained by an identity: 170 MHz / 272 = **625,000 exactly**,
so `beatTicks x frame = 625,000` for any choice. Only divisors of 625,000
(= 2³ × 5⁷) come out exact, and none of the four above is one — the errors are
tiny enough not to matter. ARR is 16 bits, which floors the frame rate around
9.5 Hz.

One argument for 50 Hz that I could not settle from here: matching
`SCREEN_REFRESH_HZ` to the local mains makes the frame rate an exact multiple of
the supply ripple and holds that artefact still on screen. Whether any ripple
reaches the traces is a board question.

### Channel selection

Two optoMOS relay drives, `Drive_Relay_A` on PB5 and `Drive_Relay_B` on PB6 —
same bank, so setting one and clearing the other is a single `BSRR` store and
the pair can never be seen half-changed. Deliberately *not* part of the HSIO
block: these are static for a whole field where HSIO changes every beat, and
keeping them out leaves the two spare HSIO bits for something that needs the DMA.

`Channel_Mode` is `CHANNEL_A`, `CHANNEL_B` or `CHANNEL_ALT`. A and B just keep
re-asserting their pin every field; ALT toggles A and drives B as its inverse.

The field boundary comes from the **Y DMA's transfer-complete interrupt**, which
fires as the last `YDAC` entry is loaded. That raises a flag; the switch itself
happens at the next index-256 crossing in the per-beat interrupt, so the relays
move while the beam is blanked. Taking the boundary from the DMA rather than a
software frame counter matters — a counter that slipped one frame would drift
the swap into the middle of a field and stay there.

**Settling budget: 81.7 µs**, the retrace window. Check that against the optoMOS
turn-on and turn-off times; anything slower shows up as a corrupted curve 0.
Note also that both lines move in one store, so if the parts turn off slower
than they turn on there is a brief window with both conducting. Splitting the
switch into clear-both-then-set-one across two retrace indices fixes that, but
only helps if the relays are fast enough for it to matter.

### Fault path

Every beat, ADC2 converts the current sense and the interrupt checks it:

- `sample > CurrentLimit` → trip, then `OverCurrent_Handler(sample)`
- else `sample * XDAC[index] > PowerLimit` → trip, then `OverPower_Handler(product)`

A trip clears `DAC_CR_EN1` and writes BLANKING with a bare BSRR set. Index 257
re-enables the DAC. Both handlers are defined in the sketch and only count —
they run at the beat rate.

**Assumption:** the spec says "a small integer multiply with the read current"
without naming the multiplicand. The X DAC word for that beat is the only
quantity in the beat that makes the product a power, so that is what is used.

Cost: the interrupt runs on every beat — 163.2 kHz, one every 6.13 µs, roughly
11% of the core. If the frame rate has to climb much past 600 Hz, move the
current comparison to the ADC analog watchdog so the common case needs no
interrupt at all.

## Control table

Ten rows, five columns: `LowerBound`, `UpperBound`, `Value`, `ControlOptions`,
`ControlDirty`. Row names are an enum (`CTRL_X_SWEEP_END` … `CTRL_AUX`), which
generates identical code to `#define`s — the index folds into the addressing
mode either way — but also hands the compiler `CTRL_COUNT`, so the table and the
name list cannot drift.

A row is exactly 8 bytes, deliberately: the compiler indexes it with a shift
instead of a multiply.

Options are `CTRL_OPTION_ROLLOVER` (0) and `CTRL_OPTION_LIMIT` (1).
`CurrentControl` holds the selected row or `NO_CONTROL` (0xFF).

`Control_Set_Lower/Upper/Value/Options`, `Control_Get_position`,
`Control_Clean`, `Control_Is_Dirty`, `SelectControl`, `Control_Step`.

**Note:** `Control_Set_Value()` does *not* raise the dirty flag. Dirty means
"the user turned the knob" and the main loop acts on it; a programmatic write
raising it would make the loop chase its own tail. Only `Control_Step()` sets it.

`Control_Step()` does the bounds work in 32-bit signed, because with encoder
acceleration a delta can be 25 at a time and a 16-bit intermediate would wrap
straight past the bound it was supposed to stop at.

## Front panel

The encoder goes to **TIM3 in quadrature mode**, not to pin-change interrupts.
The counter cannot miss a transition however long the loop stalls, and the
capture input filter debounces the contacts in hardware: `IC1F`/`IC2F` = `0b1111`
needs eight consecutive agreeing samples before an edge is accepted — about
1.5 µs at 170 MHz, longer than the bounce on a detented encoder, and free.

Encoder mode 3 counts both edges on both channels, so one detent is four counts.

Proportional speed comes off the interval between detents:

| Interval | Step |
| --- | --- |
| ≤ 8 ms | 25 |
| ≤ 15 ms | 10 |
| ≤ 30 ms | 5 |
| ≤ 60 ms | 2 |
| slower | 1 |

The button is debounced in software (5 ms), and on press sets `CurrentControl`
to `NO_CONTROL` and calls `EncoderClicked()` — which is where the selection
state machine will go.

I2C1 is brought up on PB8/PB9 through `Wire`, with the key-bus interrupt on PB10
as a falling-edge EXTI feeding `FrontPanel_I2cIrqPending()`.

## Clocks

HSI16 → PLL → 170 MHz (M=4, N=85, R=2), boost mode, 4 wait states. USB from
HSI48 with CRS trimming against host SOF. No crystal assumed. **APB1 is left at
HCLK on purpose** — the sweep engine computes timer periods from
`SystemCoreClock` and assumes no APB prescaler.

## Not yet run on hardware

It builds clean, and the pin mappings and every register field name were checked
against the installed core rather than recalled. But nothing here has been on a
board. The clock setup, the DMA/DAC/ADC bring-up and the bootloader jump are
verified to compile and no more.

The serial derivation and the bootloader jump come from `../busmaster_probe.ino`
(STM32F411), which is running code from a different project. That file is
**reference only** — do not edit it, and it sits outside this sketch folder so it
is never compiled here.
