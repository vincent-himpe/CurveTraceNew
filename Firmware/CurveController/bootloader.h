#pragma once
//----------------------------------------------------------------------------
// bootloader.h - hand the part over to the ROM DFU loader.
//----------------------------------------------------------------------------

// Does not return. Tears down USB, the clock tree and every peripheral, then
// jumps to system memory. The host sees a detach followed by an ST DFU device,
// which is what lets a reflash be scripted without touching BOOT0.
void bootloaderJump(void) __attribute__((noreturn));
