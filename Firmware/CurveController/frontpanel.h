#ifndef FRONTPANEL_H
#define FRONTPANEL_H
/*
 * frontpanel.h - rotary encoder, its button, and the I2C key bus.
 */

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Brings up TIM3 in encoder mode, the button pin, I2C1 and the key-bus
 * interrupt input. */
void FrontPanel_Begin(void);

/*
 * Poll from the main loop. Converts encoder movement into Control_Step() calls
 * and debounces the button. Nothing here is time critical - it is a human
 * turning a knob - so it deliberately runs at loop rate rather than in an
 * interrupt.
 */
void FrontPanel_Service(void);

/* True once per falling edge on the key-bus interrupt line; consumes the flag. */
bool FrontPanel_I2cIrqPending(void);

/*
 * Called when the encoder button is pressed. CurrentControl has already been
 * set to NO_CONTROL by the time this runs. Defined by the application.
 */
void EncoderClicked(void);

#ifdef __cplusplus
}
#endif

#endif /* FRONTPANEL_H */
