/*
 * i2c_sensors.c  –  I2C bus, MAX30102 (real BPM via PBA algorithm) + LIS3DH
 *
 * Heart-rate measurement upgrade
 * ────────────────────────────────
 * The old code used a crude IR-intensity proxy (avg_ir / 1 000 000 × 100).
 * This version uses the SparkFun / Maxim PBA beat-detection algorithm
 * (heart_rate.c / heart_rate.h).  Every IR sample drained from the FIFO is
 * passed to hr_process_sample(); when a valid beat is confirmed the 4-sample
 * rolling BPM average in heart_rate.c is updated.  Call i2c_sensors_get_bpm()
 * from any task to read it.
 *
 * MAX30102 configuration changes
 * ────────────────────────────────
 * Old: SpO2 mode (0x03), 6 bytes/sample, no soft-reset, no FIFO pointers.
 * New (matches SparkFun / uploaded reference):
 *   1. Soft reset (MODE=0x40)           clears all registers
 *   2. Read INTR_STATUS_1/2             clears pending interrupt flags
 *   3. Reset FIFO_WR_PTR/OVF/RD_PTR    start from a clean FIFO
 *   4. FIFO_CONFIG = 0x20               no sample averaging (best AC for PBA)
 *   5. SPO2_CONFIG = 0x2B               200 sps, 411 µs pulse width
 *   6. LED1_PA     = 0x36               RED  ~11 mA
 *   7. LED2_PA     = 0x24               IR    ~7 mA
 *   8. MODE_CONFIG = 0x02               HR-only (3 bytes/sample, IR only)
 *
 * FIFO reading
 * ────────────
 * Old: reads 6 bytes blindly on a fixed 50 ms timer.
 * New: reads WR_PTR and RD_PTR each cycle and drains all available samples
 *      (up to 16).  Each 18-bit IR value is fed to hr_process_sample().
 *      The 10 ms task delay matches 200 sps (~5 ms/sample) so backlog stays ≤2.
 *
 * Previous fixes retained
 * ────────────────────────
 * • i2c_master_bus_add_device() memory-leak fix (one handle per sensor, created
 *   in init, reused on every transaction).
 * • LIS3DH NACK retry loop (power-on reset can take up to 20 ms).
 */

#include "I2C_sensor.h"
#include "heart_rate.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "inttypes.h"

static const char *TAG = "i2c_sensors";

/* ── I2C bus config ───────────────────────────────────────────────── */
#define I2C_MASTER_TIMEOUT_MS  1000
#define I2C_SDA_GPIO           GPIO_NUM_47
#define I2C_SCL_GPIO           GPIO_NUM_48

/* ── MAX30102 full register map ───────────────────────────────────── */
#define MAX30102_ADDR              0x57
#define MAX30102_REG_INTR_STATUS_1 0x00
#define MAX30102_REG_INTR_STATUS_2 0x01
#define MAX30102_REG_FIFO_WR_PTR   0x04
#define MAX30102_REG_OVF_COUNTER   0x05
#define MAX30102_REG_FIFO_RD_PTR   0x06
#define MAX30102_REG_FIFO_DATA     0x07
#define MAX30102_REG_FIFO_CONFIG   0x08
#define MAX30102_REG_MODE_CONFIG   0x09
#define MAX30102_REG_SPO2_CONFIG   0x0A
#define MAX30102_REG_LED1_PA       0x0C   /* RED LED current */
#define MAX30102_REG_LED2_PA       0x0D   /* IR  LED current */

/* ── LIS3DH register map ──────────────────────────────────────────── */
#define LIS3DH_ADDR          0x18
#define LIS3DH_REG_CTRL1     0x20
#define LIS3DH_REG_OUT_X_L   0x28

/* ── Persistent device handles (created once, reused forever) ─────── */
static i2c_master_dev_handle_t s_max30102_dev = NULL;
static i2c_master_dev_handle_t s_lis3dh_dev   = NULL;

/* ── Shared sensor state ──────────────────────────────────────────── */
static uint32_t s_ir_value   = 0;
static uint32_t s_red_value  = 0;   /* always 0 in HR-only mode        */
static uint32_t s_hr_samples[HR_SAMPLE_COUNT];
static int      s_hr_index   = 0;
static int      s_bpm        = 0;   /* latest PBA 4-beat averaged BPM  */

static int16_t s_accel_x = 0, s_accel_y = 0, s_accel_z = 0;
static int16_t s_base_x  = 0, s_base_y  = 0, s_base_z  = 0;

/* ══════════════════════════════════════════════════════════════════
 * I2C bus
 * ══════════════════════════════════════════════════════════════════ */

void i2c_sensors_bus_init(i2c_master_bus_handle_t *out_handle)
{
    i2c_master_bus_config_t cfg = {
        .i2c_port             = I2C_NUM_0,
        .sda_io_num           = I2C_SDA_GPIO,
        .scl_io_num           = I2C_SCL_GPIO,
        .clk_source           = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt    = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, out_handle));
    ESP_LOGI(TAG, "I2C bus initialised (SDA=%d SCL=%d)",
             I2C_SDA_GPIO, I2C_SCL_GPIO);
}

/* ══════════════════════════════════════════════════════════════════
 * MAX30102 low-level helpers
 * ══════════════════════════════════════════════════════════════════ */

static esp_err_t max_wr(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_max30102_dev, buf, sizeof(buf),
                               I2C_MASTER_TIMEOUT_MS);
}

static esp_err_t max_r1(uint8_t reg, uint8_t *out)
{
    return i2c_master_transmit_receive(s_max30102_dev,
                                       &reg, 1, out, 1,
                                       I2C_MASTER_TIMEOUT_MS);
}

static esp_err_t max_rn(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_max30102_dev,
                                       &reg, 1, data, len,
                                       I2C_MASTER_TIMEOUT_MS);
}

/* ══════════════════════════════════════════════════════════════════
 * MAX30102 init
 * ══════════════════════════════════════════════════════════════════ */

void max30102_sensor_init(i2c_master_bus_handle_t bus)
{
    /* ── Create device handle once ───────────────────────────────── */
    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = MAX30102_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dcfg, &s_max30102_dev));

    /* ── 1. Soft reset ───────────────────────────────────────────── */
    max_wr(MAX30102_REG_MODE_CONFIG, 0x40);
    vTaskDelay(pdMS_TO_TICKS(10));

    /* ── 2. Clear interrupt flags (read-to-clear) ────────────────── */
    uint8_t dummy;
    max_r1(MAX30102_REG_INTR_STATUS_1, &dummy);
    max_r1(MAX30102_REG_INTR_STATUS_2, &dummy);

    /* ── 3. Reset FIFO pointers ──────────────────────────────────── */
    max_wr(MAX30102_REG_FIFO_WR_PTR,  0x00);
    max_wr(MAX30102_REG_OVF_COUNTER,  0x00);
    max_wr(MAX30102_REG_FIFO_RD_PTR,  0x00);

    /* ── 4. FIFO config: no averaging (max AC amplitude for PBA) ─── */
    max_wr(MAX30102_REG_FIFO_CONFIG, 0x20);

    /* ── 5. SpO2 config: 200 sps, 411 µs pulse width ────────────── */
    max_wr(MAX30102_REG_SPO2_CONFIG, 0x2B);

    /* ── 6. LED currents: RED ~11 mA, IR ~7 mA ──────────────────── */
    max_wr(MAX30102_REG_LED1_PA, 0x36);   /* RED */
    max_wr(MAX30102_REG_LED2_PA, 0x24);   /* IR  */

    /* ── 7. HR-only mode: 3 bytes/sample (IR only) ───────────────── */
    max_wr(MAX30102_REG_MODE_CONFIG, 0x02);

    /* ── 8. Initialise the PBA heart-rate algorithm ──────────────── */
    hr_init();

    ESP_LOGI(TAG, "MAX30102 initialised (HR-only, 200 sps, 411 µs, PBA enabled)");
}

/* Drain all samples currently in the FIFO using WR_PTR / RD_PTR tracking.
 * Each 18-bit IR sample is fed to hr_process_sample(); when a beat is
 * confirmed s_bpm is updated.  Returns the number of samples consumed.     */
static int max30102_drain_fifo(void)
{
    uint8_t wr_ptr = 0, rd_ptr = 0;
    if (max_r1(MAX30102_REG_FIFO_WR_PTR, &wr_ptr) != ESP_OK) return 0;
    if (max_r1(MAX30102_REG_FIFO_RD_PTR, &rd_ptr) != ESP_OK) return 0;

    int available = (int)((wr_ptr - rd_ptr) & 0x1F); /* 32-entry ring */
    if (available <= 0) return 0;
    if (available > 16) available = 16;               /* burst guard   */

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

    for (int i = 0; i < available; i++) {
        uint8_t raw[3];
        if (max_rn(MAX30102_REG_FIFO_DATA, raw, sizeof(raw)) != ESP_OK)
            return i;

        /* 18-bit IR value (HR-only mode: 3 bytes per sample) */
        uint32_t ir = (((uint32_t)raw[0] << 16) |
                       ((uint32_t)raw[1] <<  8) |
                        (uint32_t)raw[2]) & 0x3FFFF;

        s_ir_value = ir;
        s_hr_samples[s_hr_index] = ir;
        s_hr_index = (s_hr_index + 1) % HR_SAMPLE_COUNT;

        if (hr_process_sample(ir, now_ms)) {
            s_bpm = hr_get_bpm();
            ESP_LOGD(TAG, "Beat! BPM=%d  IR=%" PRIu32, s_bpm, ir);
        }
    }
    return available;
}

/* ══════════════════════════════════════════════════════════════════
 * LIS3DH helpers
 *
 * Split into two functions so the handle allocation (never retried)
 * is separate from the CTRL1 write (retried on NACK during power-on).
 * ══════════════════════════════════════════════════════════════════ */

static void lis3dh_create_device(i2c_master_bus_handle_t bus)
{
    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = LIS3DH_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dcfg, &s_lis3dh_dev));
}

static esp_err_t lis3dh_configure(void)
{
    uint8_t data[2] = {LIS3DH_REG_CTRL1, 0x57}; /* 100 Hz, all axes */
    return i2c_master_transmit(s_lis3dh_dev, data, sizeof(data),
                               I2C_MASTER_TIMEOUT_MS);
}

static esp_err_t lis3dh_read_accel(void)
{
    uint8_t reg  = LIS3DH_REG_OUT_X_L | 0x80; /* auto-increment */
    uint8_t data[6];
    esp_err_t err = i2c_master_transmit_receive(s_lis3dh_dev,
                                                 &reg, 1,
                                                 data, sizeof(data),
                                                 I2C_MASTER_TIMEOUT_MS);
    if (err != ESP_OK) return err;

    s_accel_x = (int16_t)((data[1] << 8) | data[0]);
    s_accel_y = (int16_t)((data[3] << 8) | data[2]);
    s_accel_z = (int16_t)((data[5] << 8) | data[4]);
    return ESP_OK;
}

/* ══════════════════════════════════════════════════════════════════
 * FreeRTOS tasks
 * ══════════════════════════════════════════════════════════════════ */

void sensor_task(void *pvParameter)
{
    /* max30102_sensor_init() called by app_main before task creation.  */
    (void)pvParameter;
    while (1) {
        max30102_drain_fifo();
        vTaskDelay(pdMS_TO_TICKS(10)); /* 100 Hz poll; sensor at 200 sps */
    }
}

void accel_task(void *pvParameter)
{
    i2c_master_bus_handle_t bus = (i2c_master_bus_handle_t)pvParameter;

    /* ── Step 1: create device handle (once, never retried) ──────── */
    lis3dh_create_device(bus);

    /* ── Step 2: write CTRL1 with retry ─────────────────────────────
     * LIS3DH can NACK during internal power-on reset (up to ~20 ms).
     * Retry up to 20 × 10 ms = 200 ms budget.                        */
    esp_err_t err = ESP_FAIL;
    for (int attempt = 1; attempt <= 20; attempt++) {
        err = lis3dh_configure();
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "LIS3DH initialised (attempt %d)", attempt);
            break;
        }
        ESP_LOGW(TAG, "LIS3DH NACK on attempt %d – retrying in 10 ms", attempt);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LIS3DH init failed after 20 attempts – accel disabled");
        vTaskDelete(NULL);
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(100)); /* settle after CTRL1 write */
    while (1) {
        lis3dh_read_accel();
        vTaskDelay(pdMS_TO_TICKS(50)); /* 20 Hz */
    }
}

/* ══════════════════════════════════════════════════════════════════
 * Public state getters
 * ══════════════════════════════════════════════════════════════════ */

uint32_t i2c_sensors_get_ir(void)  { return s_ir_value;  }
uint32_t i2c_sensors_get_red(void) { return s_red_value; } /* 0 in HR-only */

float i2c_sensors_get_avg_ir(void)
{
    uint64_t sum = 0;
    for (int i = 0; i < HR_SAMPLE_COUNT; i++) sum += s_hr_samples[i];
    return (float)sum / HR_SAMPLE_COUNT;
}

int i2c_sensors_get_bpm(void)
{
    return s_bpm;
}

void i2c_sensors_get_accel(int16_t *x, int16_t *y, int16_t *z)
{
    if (x) *x = s_accel_x;
    if (y) *y = s_accel_y;
    if (z) *z = s_accel_z;
}

void i2c_sensors_get_base_accel(int16_t *bx, int16_t *by, int16_t *bz)
{
    if (bx) *bx = s_base_x;
    if (by) *by = s_base_y;
    if (bz) *bz = s_base_z;
}

void i2c_sensors_calibrate_baseline(void)
{
    int32_t sx = 0, sy = 0, sz = 0;
    for (int i = 0; i < 10; i++) {
        sx += s_accel_x;
        sy += s_accel_y;
        sz += s_accel_z;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    s_base_x = (int16_t)(sx / 10);
    s_base_y = (int16_t)(sy / 10);
    s_base_z = (int16_t)(sz / 10);
    ESP_LOGI(TAG, "Accel baseline: X=%d  Y=%d  Z=%d",
             s_base_x, s_base_y, s_base_z);
}