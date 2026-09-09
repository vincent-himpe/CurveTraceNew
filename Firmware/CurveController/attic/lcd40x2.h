#pragma once
//----------------------------------------------------------------------------
// lcd40x2.h - HD44780 40x2 character LCD, 4 bit bus, R/W strapped low.
//
// Self contained rather than LiquidCrystal, because the data nibble sits on
// four contiguous port bits (PC8..PC11) and can be pushed with one BSRR write,
// and because with R/W grounded every delay has to be a worst case constant.
//----------------------------------------------------------------------------

#include <Arduino.h>
#include "board_pins.h"

class Lcd40x2 : public Print {
public:
    void begin();

    void clear();
    void home();
    void setCursor(uint8_t col, uint8_t row);
    void cursorOff();
    void cursorOn(bool blink = false);
    void display(bool on);

    // Writes text left-padded/right-padded to `width`, so a shorter value
    // overwrites whatever the previous frame left behind. Avoids a full clear()
    // on every refresh, which visibly flickers on a 40x2 panel.
    void printField(uint8_t col, uint8_t row, const char *text, uint8_t width);

    // Print interface.
    virtual size_t write(uint8_t c) override;
    using Print::write;

private:
    void command(uint8_t value);
    void send(uint8_t value, bool isData);
    void writeNibble(uint8_t nibble);
    void pulseEnable();

    uint8_t displayControl_ = 0x0C;   // display on, cursor off, blink off
};

extern Lcd40x2 Lcd;
