#pragma once
//----------------------------------------------------------------------------
// usb_identity.h - iProduct and iSerialNumber for the CDC device.
//----------------------------------------------------------------------------

#include <Arduino.h>

// Derives the serial from the die UID and installs the descriptor hooks.
// MUST be called before Serial.begin(), which is what triggers CDC_init() and
// reads the descriptor table.
void usbIdentityBegin(void);

// The derived serial, as reported to the host. Valid after usbIdentityBegin().
const char *usbSerialString(void);

// The product string, as reported to the host.
const char *usbProductString(void);
