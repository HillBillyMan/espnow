/*
 * ESP-IDF I2S Audio – Microphone (RX) & Amplifier (TX)
 *
 * Reads sound from an I2S microphone (e.g., INMP441) on I2S_NUM_0
 * and sends it directly to an I2S amplifier (e.g., MAX98357A) on I2S_NUM_1.
 *
 * setup_audio()       – install both I2S drivers
 * i2s_audio_read()    – blocking read from the microphone
 * i2s_audio_write()   – blocking write to the amplifier
 * i2s_audio_task()    – simple loopback passthrough (kept for standalone testing)
 */
#ifndef I2S_AUDIO_H
#define I2S_AUDIO_H

#include <stddef.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"

/* Number of int16_t samples read/written per call – must match AUDIO_PAYLOAD_SAMPLES
 * in espnow_handler.c (124 samples × 2 bytes = 248 bytes, fits in the 250-byte payload). */
#define I2S_READ_SAMPLES 124

/* Initialize I2S RX (mic) and TX (amp) drivers. Call once from app_main(). */
void setup_audio(void);

/**
 * @brief  Blocking read from the microphone.
 * @param  buf        Destination buffer (int16_t array, I2S_READ_SAMPLES elements).
 * @param  buf_bytes  Size of buf in bytes.
 * @param  bytes_read Actual bytes read (set by driver).
 * @return ESP_OK on success.
 */
esp_err_t i2s_audio_read(int16_t *buf, size_t buf_bytes, size_t *bytes_read);

/**
 * @brief  Blocking write to the amplifier.
 * @param  buf         Source buffer (int16_t array).
 * @param  buf_bytes   Number of bytes to write.
 * @param  bytes_written Actual bytes written (set by driver).
 * @return ESP_OK on success.
 */
esp_err_t i2s_audio_write(const int16_t *buf, size_t buf_bytes, size_t *bytes_written);

/* Simple passthrough task – reads mic, writes amp. Kept for standalone testing. */
void i2s_audio_task(void *pvParameter);

#endif /* I2S_AUDIO_H */