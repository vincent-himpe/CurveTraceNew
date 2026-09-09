#include "lcd40x2.h"

Lcd40x2 Lcd;

//----------------------------------------------------------------------------
// HD44780 command set
//----------------------------------------------------------------------------
static const uint8_t CMD_CLEAR          = 0x01;
static const uint8_t CMD_HOME           = 0x02;
static const uint8_t CMD_ENTRY_MODE     = 0x04;   // | 0x02 increment, no shift
static const uint8_t CMD_DISPLAY_CTRL   = 0x08;   // | 0x04 on | 0x02 cursor | 0x01 blink
static const uint8_t CMD_FUNCTION_SET   = 0x20;   // | 0x10 8bit | 0x08 two line
static const uint8_t CMD_SET_DDRAM      = 0x80;

// DDRAM base of each line on a single-controller 40x2 module.
static const uint8_t kRowOffset[CC_LCD_ROWS] = { 0x00, 0x40 };

// The data nibble occupies PC8..PC11.
static const uint32_t kDataShift = 8;
static const uint32_t kDataMask  = 0x0Fu << kDataShift;

void Lcd40x2::begin()
{
    pinMode(CC_PIN_LCD_DB4, OUTPUT);
    pinMode(CC_PIN_LCD_DB5, OUTPUT);
    pinMode(CC_PIN_LCD_DB6, OUTPUT);
    pinMode(CC_PIN_LCD_DB7, OUTPUT);
    pinMode(CC_PIN_LCD_E,  OUTPUT);
    pinMode(CC_PIN_LCD_RS, OUTPUT);

    digitalWrite(CC_PIN_LCD_E,  LOW);
    digitalWrite(CC_PIN_LCD_RS, LOW);

    // Power-on reset sequence from the HD44780 datasheet. The controller comes
    // up in 8 bit mode and has to be walked down to 4 bit; these three 0x3
    // nibbles are the documented way to get there from any starting state.
    delay(50);                       // >40 ms after Vcc reaches 2.7 V
    writeNibble(0x03); delay(5);     // >4.1 ms
    writeNibble(0x03); delayMicroseconds(150);
    writeNibble(0x03); delayMicroseconds(150);
    writeNibble(0x02);               // now in 4 bit mode
    delayMicroseconds(150);

    command(CMD_FUNCTION_SET | 0x08);        // 4 bit, 2 line, 5x8 font
    command(CMD_DISPLAY_CTRL);               // display off while configuring
    command(CMD_CLEAR); delay(2);
    command(CMD_ENTRY_MODE | 0x02);          // increment, no display shift

    displayControl_ = CMD_DISPLAY_CTRL | 0x04;   // display on, no cursor
    command(displayControl_);
}

void Lcd40x2::clear()
{
    command(CMD_CLEAR);
    delay(2);                        // clear takes ~1.52 ms
}

void Lcd40x2::home()
{
    command(CMD_HOME);
    delay(2);
}

void Lcd40x2::setCursor(uint8_t col, uint8_t row)
{
    if (row >= CC_LCD_ROWS) row = CC_LCD_ROWS - 1;
    if (col >= CC_LCD_COLS) col = CC_LCD_COLS - 1;
    command(CMD_SET_DDRAM | (kRowOffset[row] + col));
}

void Lcd40x2::cursorOff()
{
    displayControl_ &= ~0x03;
    command(displayControl_);
}

void Lcd40x2::cursorOn(bool blink)
{
    displayControl_ |= 0x02;
    if (blink) displayControl_ |= 0x01;
    else       displayControl_ &= ~0x01;
    command(displayControl_);
}

void Lcd40x2::display(bool on)
{
    if (on) displayControl_ |= 0x04;
    else    displayControl_ &= ~0x04;
    command(displayControl_);
}

void Lcd40x2::printField(uint8_t col, uint8_t row, const char *text, uint8_t width)
{
    setCursor(col, row);
    uint8_t i = 0;
    while (i < width && text[i] != '\0') {
        write((uint8_t)text[i]);
        i++;
    }
    while (i < width) {
        write((uint8_t)' ');
        i++;
    }
}

size_t Lcd40x2::write(uint8_t c)
{
    send(c, true);
    return 1;
}

//----------------------------------------------------------------------------
// Low level
//----------------------------------------------------------------------------

void Lcd40x2::command(uint8_t value)
{
    send(value, false);
}

void Lcd40x2::send(uint8_t value, bool isData)
{
    digitalWrite(CC_PIN_LCD_RS, isData ? HIGH : LOW);
    writeNibble(value >> 4);
    writeNibble(value & 0x0F);

    // R/W is grounded so the busy flag cannot be polled. Every instruction
    // except clear and home completes in 37 us at the nominal 270 kHz internal
    // oscillator; 50 us covers a slow part.
    delayMicroseconds(50);
}

void Lcd40x2::writeNibble(uint8_t nibble)
{
    const uint32_t bits = (uint32_t)(nibble & 0x0F) << kDataShift;
    GPIOC->BSRR = bits | ((kDataMask & ~bits) << 16);
    pulseEnable();
}

void Lcd40x2::pulseEnable()
{
    digitalWrite(CC_PIN_LCD_E, LOW);
    delayMicroseconds(1);
    digitalWrite(CC_PIN_LCD_E, HIGH);
    delayMicroseconds(1);            // enable pulse must be >450 ns
    digitalWrite(CC_PIN_LCD_E, LOW);
    delayMicroseconds(1);
}
