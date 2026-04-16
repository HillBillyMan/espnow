#include "i2s_audio.h"
#include "driver/i2s_std.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "i2s_audio";

// ==================== I2S CONFIGURATION ======================
// RX (Microphone) - I2S_NUM_0
#define I2S_RX_PORT         I2S_NUM_0
#define I2S_RX_WS_PIN       7
#define I2S_RX_SD_PIN       5  // Data IN
#define I2S_RX_SCK_PIN      6

// TX (Amplifier) - I2S_NUM_1
#define I2S_TX_PORT         I2S_NUM_1
#define I2S_TX_WS_PIN       10 // LRC
#define I2S_TX_SD_PIN       12 // Data OUT
#define I2S_TX_SCK_PIN      11 // BCLK

// Common I2S Config
#define I2S_SAMPLE_RATE     16000
#define I2S_SAMPLE_BITS     I2S_DATA_BIT_WIDTH_16BIT
#define I2S_READ_SAMPLES    64

// New v5+ I2S Channel Handles
i2s_chan_handle_t rx_chan = NULL;
i2s_chan_handle_t tx_chan = NULL;

void setup_audio(void) {
    // ---------------------------------------------------------
    // 1. Configure the Microphone (RX)
    // ---------------------------------------------------------
    
    // Allocate the channel
    i2s_chan_config_t rx_chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_RX_PORT, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&rx_chan_cfg, NULL, &rx_chan));

    // Configure the standard mode parameters
    i2s_std_config_t rx_std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(I2S_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_SAMPLE_BITS, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED, 
            .bclk = I2S_RX_SCK_PIN,
            .ws   = I2S_RX_WS_PIN,
            .dout = I2S_GPIO_UNUSED,
            .din  = I2S_RX_SD_PIN,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };
    
    // Initialize and enable the RX channel
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_chan, &rx_std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_chan));

    // ---------------------------------------------------------
    // 2. Configure the Amplifier (TX)
    // ---------------------------------------------------------
    
    // Allocate the channel
    i2s_chan_config_t tx_chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_TX_PORT, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&tx_chan_cfg, &tx_chan, NULL));

    // Configure the standard mode parameters
    i2s_std_config_t tx_std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(I2S_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_SAMPLE_BITS, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_TX_SCK_PIN,
            .ws   = I2S_TX_WS_PIN,
            .dout = I2S_TX_SD_PIN,
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };
    
    // Initialize and enable the TX channel
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_chan, &tx_std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_chan));
    
    ESP_LOGI(TAG, "Audio I2S Initialized using v5+ API");
}

void i2s_audio_task(void *pvParameter) {
    size_t bytes_read = 0;
    size_t bytes_written = 0;
    int16_t sBuffer[I2S_READ_SAMPLES];

    while (1) {
        // Read from Microphone using the new channel API
        if (i2s_channel_read(rx_chan, sBuffer, sizeof(sBuffer), &bytes_read, portMAX_DELAY) == ESP_OK) {
            
            // Write to Amplifier using the new channel API
            if (bytes_read > 0) {
                i2s_channel_write(tx_chan, sBuffer, bytes_read, &bytes_written, portMAX_DELAY);
            }
        }
    }
}