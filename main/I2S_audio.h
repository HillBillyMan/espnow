/*
 * ESP-IDF I2S Microphone to Amplifier Passthrough
 *
 * Reads sound from an I2S microphone (e.g., INMP441) on I2S_NUM_0
 * and sends it directly to an I2S amplifier (e.g., MAX98357A) on I2S_NUM_1.
 */
#ifndef I2S_AUDIO_H
#define I2S_AUDIO_H

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Initialize I2S RX and TX drivers
void setup_audio(void);

// The task loop that reads Mic and writes to Amp
void i2s_audio_task(void *pvParameter);

#endif /* I2S_AUDIO_H */