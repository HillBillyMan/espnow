/*
 * ESP-IDF I2S Audio – Microphone (RX on I2S_NUM_0) & Amplifier (TX on I2S_NUM_1)
 */

#include "I2S_audio.h"
#include "driver/i2s.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "i2s_audio";

/* ====================== Pin / port definitions ====================== */

// RX – Microphone (e.g. INMP441)
#define I2S_RX_PORT     I2S_NUM_0
#define I2S_RX_WS_PIN   7
#define I2S_RX_SD_PIN   5   // Data IN
#define I2S_RX_SCK_PIN  6

// TX – Amplifier (e.g. MAX98357A)
#define I2S_TX_PORT     I2S_NUM_1
#define I2S_TX_WS_PIN   10  // LRC
#define I2S_TX_SD_PIN   12  // Data OUT
#define I2S_TX_SCK_PIN  11  // BCLK

// Common audio settings
#define I2S_SAMPLE_RATE   16000
#define I2S_SAMPLE_BITS   I2S_BITS_PER_SAMPLE_16BIT
#define I2S_DMA_BUF_LEN   64
#define I2S_DMA_BUF_COUNT 8

/* ========================= Driver setup ============================ */

void setup_audio(void)
{
    /* --- Microphone (RX) --- */
    i2s_config_t rx_cfg = {
        .mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
        .sample_rate          = I2S_SAMPLE_RATE,
        .bits_per_sample      = I2S_SAMPLE_BITS,
        .channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count        = I2S_DMA_BUF_COUNT,
        .dma_buf_len          = I2S_DMA_BUF_LEN,
        .use_apll             = false,
        .tx_desc_auto_clear   = false,
        .fixed_mclk           = 0,
    };
    i2s_pin_config_t rx_pins = {
        .bck_io_num   = I2S_RX_SCK_PIN,
        .ws_io_num    = I2S_RX_WS_PIN,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num  = I2S_RX_SD_PIN,
    };
    ESP_ERROR_CHECK(i2s_driver_install(I2S_RX_PORT, &rx_cfg, 0, NULL));
    ESP_ERROR_CHECK(i2s_set_pin(I2S_RX_PORT, &rx_pins));

    /* --- Amplifier (TX) --- */
    i2s_config_t tx_cfg = {
        .mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
        .sample_rate          = I2S_SAMPLE_RATE,
        .bits_per_sample      = I2S_SAMPLE_BITS,
        .channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count        = I2S_DMA_BUF_COUNT,
        .dma_buf_len          = I2S_DMA_BUF_LEN,
        .use_apll             = false,
        .tx_desc_auto_clear   = true,   /* auto-clear prevents output glitches */
    };
    i2s_pin_config_t tx_pins = {
        .bck_io_num   = I2S_TX_SCK_PIN,
        .ws_io_num    = I2S_TX_WS_PIN,
        .data_out_num = I2S_TX_SD_PIN,
        .data_in_num  = I2S_PIN_NO_CHANGE,
    };
    ESP_ERROR_CHECK(i2s_driver_install(I2S_TX_PORT, &tx_cfg, 0, NULL));
    ESP_ERROR_CHECK(i2s_set_pin(I2S_TX_PORT, &tx_pins));

    ESP_LOGI(TAG, "I2S audio initialized (RX port %d, TX port %d)", I2S_RX_PORT, I2S_TX_PORT);
}

/* ========================= Public helpers ========================== */

esp_err_t i2s_audio_read(int16_t *buf, size_t buf_bytes, size_t *bytes_read)
{
    return i2s_read(I2S_RX_PORT, buf, buf_bytes, bytes_read, portMAX_DELAY);
}

esp_err_t i2s_audio_write(const int16_t *buf, size_t buf_bytes, size_t *bytes_written)
{
    return i2s_write(I2S_TX_PORT, buf, buf_bytes, bytes_written, portMAX_DELAY);
}

/* ===================== Standalone passthrough task ================= */

void i2s_audio_task(void *pvParameter)
{
    int16_t buf[I2S_READ_SAMPLES];
    size_t bytes_read    = 0;
    size_t bytes_written = 0;

    while (1) {
        i2s_audio_read(buf, sizeof(buf), &bytes_read);
        if (bytes_read > 0) {
            i2s_audio_write(buf, bytes_read, &bytes_written);
        }
    }
}
