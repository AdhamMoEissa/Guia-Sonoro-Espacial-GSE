#ifndef I2S_OUTPUT_H
#define I2S_OUTPUT_H

#include <stddef.h>
#include <stdint.h>

// Initializes ESP32-C6 I2S peripheral in 8-slot TDM mode (slots 0..3 active)
// using 1-BCLK PCM short sync so MAX98357A amplifiers lock into TDM mode.
bool i2sOutputInit();

// Writes interleaved 4-channel int16 samples to DMA. Returns false on timeout
// or driver error so the caller can back off instead of spinning.
bool i2sOutputWrite(const int16_t* samples, size_t numBytes);

// Tears down and re-creates the TX channel after repeated write failures.
bool i2sOutputReinit();

#endif  // I2S_OUTPUT_H
