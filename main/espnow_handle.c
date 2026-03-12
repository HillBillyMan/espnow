/*
 * espnow_handle.c  –  Unified ESP-NOW layer + walkie-talkie subsystem
 *
 * All ESP-NOW logic lives here:
 *
 *   STATE-MACHINE ORDER
 *   ───────────────────
 *   1. ROLE_DISCOVERING
 *      Both devices send unencrypted BROADCAST frames.  When a peer's
 *      response with state=1 is received the device:
 *        a) Registers the peer MAC address in the ESP-NOW peer table with
 *           encrypt=true and the configured LMK (secure unicast channel).
 *        b) Stops broadcasting (send_param->broadcast = false).
 *        c) Advances to ROLE_IDLE.
 *
 *   2. ROLE_IDLE
 *      Peer is known and no PTT call is in progress.  The WT link is now
 *      fully encrypted unicast.  espnow_send_task() takes this opportunity
 *      to forward sensor JSON to the gateway at 1 Hz.
 *
 *   3. ROLE_TRANSMITTING / ROLE_RECEIVING
 *      PTT call in progress.  Sensor JSON transmissions are suspended for
 *      the duration to avoid channel contention.  When the call ends the
 *      device returns to ROLE_IDLE and sensor TX resumes.
 *
 *   SENSOR DISPATCH
 *   ───────────────
 *   unified_send_cb / unified_recv_cb  – single registered callback pair.
 *     send_cb: forwards to WT only for broadcast or WT-peer destinations,
 *              preventing sensor→gateway confirmations from giving the audio
 *              semaphore.
 *     recv_cb: routes broadcast / WT-sized packets to WT, logs the rest.
 *   espnow_wifi_init()  – initialise WiFi for ESP-NOW.
 *   espnow_init_shared() – full init: callbacks, PMK, gateway peer, WT boot.
 *   espnow_send_task()  – builds JSON from sensor getters and sends to gateway
 *                         ONLY while g_role == ROLE_IDLE.
 *
 *   WALKIE-TALKIE SUBSYSTEM
 *   ───────────────────────
 *   wt_inject_send_event / wt_inject_recv_event / wt_is_peer_mac
 *   wt_espnow_subsystem_init()  – integrated-build entry point.
 *   example_espnow_init()       – standalone-build entry point.
 *   audio_tx_task / button_task / mode_button_task / example_espnow_task
 *
 *   mode_button_task  (BOOT button, GPIO 0, active-LOW)
 *   ────────────────
 *   Toggles between ROLE_DISCOVERING and ROLE_IDLE on each press:
 *     ROLE_DISCOVERING → ROLE_IDLE   : stops broadcasting, enters
 *                                      sensor-only mode (no WT peer needed).
 *     Any other role   → ROLE_DISCOVERING : aborts any active PTT call,
 *                                      removes the previously registered
 *                                      peer MAC from the ESP-NOW table
 *                                      (if present), resets the send-param
 *                                      block, and fires a fresh broadcast
 *                                      so a new peer can be found.
 */

#include "espnow_handle.h"
#include "I2S_audio.h"
#include "I2C_sensor.h"
#include "gas_sensor.h"
#include "system.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <assert.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "nvs_flash.h"
#include "esp_random.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_crc.h"
#include "driver/gpio.h"

static const char *TAG = "espnow";

/* ══════════════════════════════════════════════════════════════════
 * Module-level constants
 * ══════════════════════════════════════════════════════════════════ */

#define ESPNOW_MAXDELAY          512

/* 124 int16_t samples = 248 bytes → fits the 250-byte payload field.
 * At 16 kHz mono this is ~7.75 ms of audio per ESP-NOW frame.       */
#define AUDIO_PAYLOAD_SAMPLES    124
#define AUDIO_PAYLOAD_BYTES      (AUDIO_PAYLOAD_SAMPLES * sizeof(int16_t))

#define BTN_DEBOUNCE_MS          20

/* ══════════════════════════════════════════════════════════════════
 * Exported globals (declared extern in espnow_handle.h)
 * ══════════════════════════════════════════════════════════════════ */

/* Broadcast MAC – used by IS_BROADCAST_ADDR across translation units  */
uint8_t s_example_broadcast_mac[ESP_NOW_ETH_ALEN] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

/* Sensor gateway MAC                                                   */
uint8_t g_gateway_mac[ESP_NOW_ETH_ALEN] = {
    0x94, 0xa9, 0x90, 0x0c, 0xf0, 0xe0
};

/* ══════════════════════════════════════════════════════════════════
 * Private WT state
 * ══════════════════════════════════════════════════════════════════ */

static QueueHandle_t     s_espnow_queue   = NULL;
static SemaphoreHandle_t s_send_sem       = NULL;  /* paces audio TX  */

static uint8_t         s_peer_mac[ESP_NOW_ETH_ALEN];
static volatile bool   g_peer_known = false;

static uint16_t s_seq[EXAMPLE_ESPNOW_DATA_MAX];

typedef enum {
    /* Step 1 – Unencrypted broadcast until the WT peer is found.
     *          Sensor JSON is suppressed during this phase.          */
    ROLE_DISCOVERING,

    /* Step 2 – Peer MAC registered, encrypted unicast active.
     *          Sensor JSON is forwarded to the gateway at 1 Hz.     */
    ROLE_IDLE,

    /* Step 3a – PTT held: streaming mic audio to the peer.
     *           Sensor JSON is suspended for the call duration.      */
    ROLE_TRANSMITTING,

    /* Step 3b – Peer is streaming: writing received audio to I2S.
     *           Sensor JSON is suspended for the call duration.      */
    ROLE_RECEIVING,
} device_role_t;

static volatile device_role_t g_role = ROLE_DISCOVERING;
static TaskHandle_t           s_audio_tx_handle = NULL;

/* Pointer to the discovery send-parameter block allocated in
 * wt_start_tasks().  Stored here so mode_button_task can reset the
 * broadcast state without needing the pointer as a task parameter.    */
static example_espnow_send_param_t *s_send_param = NULL;

/* Flag cleared until espnow_init_shared() completes                   */
static volatile bool s_espnow_ready = false;

/* ══════════════════════════════════════════════════════════════════
 * WT helpers: send_packet, discovery prepare/parse
 * ══════════════════════════════════════════════════════════════════ */

static esp_err_t send_packet(uint8_t type,
                              const uint8_t *payload, size_t payload_len)
{
    static example_espnow_data_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.type    = type;
    pkt.seq_num = s_seq[type]++;

    if (payload && payload_len > 0) {
        size_t n = payload_len < sizeof(pkt.payload)
                   ? payload_len : sizeof(pkt.payload);
        memcpy(pkt.payload, payload, n);
    }

    pkt.crc = 0;
    pkt.crc = esp_crc16_le(UINT16_MAX, (const uint8_t *)&pkt, sizeof(pkt));
    return esp_now_send(s_peer_mac, (const uint8_t *)&pkt, sizeof(pkt));
}

static void discovery_data_prepare(example_espnow_send_param_t *p)
{
    assert(p->len >= (int)sizeof(example_espnow_data_t));
    example_espnow_data_t *buf = (example_espnow_data_t *)p->buffer;
    buf->type    = EXAMPLE_ESPNOW_DATA_BROADCAST;
    buf->state   = p->state;
    buf->seq_num = s_seq[EXAMPLE_ESPNOW_DATA_BROADCAST]++;
    buf->crc     = 0;
    buf->magic   = p->magic;
    esp_fill_random(buf->payload, p->len - sizeof(example_espnow_data_t));
    buf->crc = esp_crc16_le(UINT16_MAX, (const uint8_t *)buf, p->len);
}

static int discovery_data_parse(const uint8_t *data, uint16_t data_len,
                                 uint8_t *state, uint16_t *seq,
                                 uint32_t *magic)
{
    if (data_len < sizeof(example_espnow_data_t)) {
        ESP_LOGE(TAG, "Packet too short: %d", data_len);
        return -1;
    }
    example_espnow_data_t tmp;
    memcpy(&tmp, data, sizeof(tmp));

    *state = tmp.state;
    *seq   = tmp.seq_num;
    *magic = tmp.magic;

    uint16_t rx_crc = tmp.crc;
    tmp.crc = 0;
    uint16_t calc = esp_crc16_le(UINT16_MAX, (const uint8_t *)&tmp,
                                  sizeof(tmp));
    if (calc != rx_crc) {
        ESP_LOGW(TAG, "CRC mismatch: got %04x want %04x", rx_crc, calc);
        return -1;
    }
    return tmp.type;
}

/* ══════════════════════════════════════════════════════════════════
 * Public injection API
 * ══════════════════════════════════════════════════════════════════ */

void wt_inject_send_event(const esp_now_send_info_t *tx_info,
                           esp_now_send_status_t      status)
{
    if (!tx_info) return;

    /* Audio mode: unblock the TX task for the next frame              */
    if (g_role == ROLE_TRANSMITTING) {
        xSemaphoreGive(s_send_sem);
        return;
    }

    /* Discovery mode: post a send event to the task queue             */
    example_espnow_event_t evt;
    evt.id = EXAMPLE_ESPNOW_SEND_CB;
    memcpy(evt.info.send_cb.mac_addr, tx_info->des_addr, ESP_NOW_ETH_ALEN);
    evt.info.send_cb.status = status;
    xQueueSend(s_espnow_queue, &evt, ESPNOW_MAXDELAY);
}

void wt_inject_recv_event(const esp_now_recv_info_t *recv_info,
                           const uint8_t *data, int len)
{
    if (!recv_info || !data || len <= 0) return;

    example_espnow_event_t evt;
    evt.id = EXAMPLE_ESPNOW_RECV_CB;
    memcpy(evt.info.recv_cb.mac_addr, recv_info->src_addr, ESP_NOW_ETH_ALEN);

    evt.info.recv_cb.data = malloc(len);
    if (!evt.info.recv_cb.data) {
        ESP_LOGE(TAG, "Malloc rx buf fail");
        return;
    }
    memcpy(evt.info.recv_cb.data, data, len);
    evt.info.recv_cb.data_len = len;

    if (xQueueSend(s_espnow_queue, &evt, ESPNOW_MAXDELAY) != pdTRUE) {
        ESP_LOGW(TAG, "WT RX queue full – frame dropped");
        free(evt.info.recv_cb.data);
    }
}

bool wt_is_peer_mac(const uint8_t *mac)
{
    return g_peer_known &&
           (memcmp(mac, s_peer_mac, ESP_NOW_ETH_ALEN) == 0);
}

/* ══════════════════════════════════════════════════════════════════
 * Unified ESP-NOW callbacks (registered once for the whole application)
 * ══════════════════════════════════════════════════════════════════ */

static void unified_send_cb(const esp_now_send_info_t *tx_info,
                             esp_now_send_status_t      status)
{
    if (!tx_info) return;
    const uint8_t *dest = tx_info->des_addr;
    /* Forward to WT only when the destination is the broadcast address
     * (discovery) or the negotiated WT peer MAC (audio frames).
     * Sensor→gateway confirmations are silently dropped so they cannot
     * spuriously give the audio semaphore during ROLE_TRANSMITTING.   */
    if (IS_BROADCAST_ADDR(dest) || wt_is_peer_mac(dest)) {
        wt_inject_send_event(tx_info, status);
    }
}

static void unified_recv_cb(const esp_now_recv_info_t *recv_info,
                             const uint8_t *data, int len)
{
    if (!recv_info || !data || len <= 0) return;

    /* BUG FIX: check the DESTINATION address, not the source address.
     * A broadcast frame arrives with des_addr = FF:FF:FF:FF:FF:FF and
     * src_addr = the sender's normal unicast MAC.  Checking src_addr
     * always returned false, so discovery frames only reached the WT
     * subsystem via the is_wt_packet fallback – which worked, but only
     * by coincidence of the size and type byte values.  Checking des_addr
     * is semantically correct and makes the routing explicit.           */
    bool is_broadcast = IS_BROADCAST_ADDR(recv_info->des_addr);

    /* WT unicast packets (audio, control, non-broadcast discovery) are
     * exactly sizeof(example_espnow_data_t) bytes and carry a type byte
     * in the range [0, EXAMPLE_ESPNOW_DATA_MAX).  Sensor JSON starts
     * with '{' (0x7B = 123 ≥ MAX) and is always shorter than 260 bytes,
     * so it never satisfies both conditions simultaneously.             */
    bool is_wt_packet =
        (len >= (int)sizeof(example_espnow_data_t)) &&
        (((const example_espnow_data_t *)data)->type < EXAMPLE_ESPNOW_DATA_MAX);

    if (is_broadcast || is_wt_packet) {
        wt_inject_recv_event(recv_info, data, len);
    } else {
        /* Sensor-channel receive: gateway ACK or future commands       */
        ESP_LOGD(TAG, "Sensor-ch rx %d bytes from " MACSTR,
                 len, MAC2STR(recv_info->src_addr));
    }
}

/* Private standalone callbacks (used by example_espnow_init only)     */
static void standalone_send_cb(const esp_now_send_info_t *tx_info,
                                esp_now_send_status_t      status)
{
    wt_inject_send_event(tx_info, status);
}

static void standalone_recv_cb(const esp_now_recv_info_t *recv_info,
                                const uint8_t *data, int len)
{
    wt_inject_recv_event(recv_info, data, len);
}

/* ══════════════════════════════════════════════════════════════════
 * Sensor JSON send task
 * ══════════════════════════════════════════════════════════════════ */

void espnow_send_task(void *pvParameter)
{
    while (1) {
        if (!s_espnow_ready) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* ── State-machine gate ──────────────────────────────────────
         * Sensor JSON must only be sent to the gateway when the WT
         * subsystem is in the IDLE state:
         *
         *   ROLE_DISCOVERING  →  suppress: WT peer not yet found;
         *                        the channel is being used for
         *                        unencrypted broadcast handshakes.
         *
         *   ROLE_TRANSMITTING /
         *   ROLE_RECEIVING    →  suppress: PTT call in progress;
         *                        sending JSON now would contend with
         *                        the real-time audio stream.
         *
         *   ROLE_IDLE         →  allow: peer is known, encrypted
         *                        unicast is established, channel
         *                        is free.
         * ──────────────────────────────────────────────────────────── */
        if (g_role == ROLE_DISCOVERING) {
            ESP_LOGD(TAG, "Sensor TX deferred – WT discovery in progress");
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (g_role != ROLE_IDLE) {
            /* ROLE_TRANSMITTING or ROLE_RECEIVING                     */
            ESP_LOGD(TAG, "Sensor TX suspended – PTT call active");
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* ── Gather readings from all sensor modules ── */
        float   bat_v       = battery_read_voltage();
        float   bat_pct     = battery_read_percentage();
        float   gas_ppm     = gas_sensor_read_ppm();
        float   avg_ir      = i2c_sensors_get_avg_ir();
        uint32_t red        = i2c_sensors_get_red();
        int     bpm         = i2c_sensors_get_bpm();
        bool    relay_on    = relay_is_active();

        int16_t ax, ay, az;
        i2c_sensors_get_accel(&ax, &ay, &az);

        /* ── Serial log ── */
        ESP_LOGI("SENSOR",
                 "BPM: %d | IR(avg): %.0f | RED: %" PRIu32
                 " | Accel: X=%d Y=%d Z=%d"
                 " | Batt: %.2fV (%.1f%%)"
                 " | Gas: %.2f ppm | Relay: %s",
                 bpm, avg_ir, red, ax, ay, az,
                 bat_v, bat_pct, gas_ppm,
                 relay_on ? "ON" : "OFF");

        /* ── JSON payload ── */
        char payload[256];
        snprintf(payload, sizeof(payload),
                 "{\"bpm\":%d,\"ir\":%.0f,\"red\":%" PRIu32
                 ",\"accel_x\":%d,\"accel_y\":%d,\"accel_z\":%d"
                 ",\"battery\":%.2f,\"battery_percent\":%.2f"
                 ",\"gas_ppm\":%.2f,\"relay\":%s}",
                 bpm, avg_ir, red, ax, ay, az,
                 bat_v, bat_pct, gas_ppm,
                 relay_on ? "true" : "false");

        /* ── Transmit to gateway ── */
        esp_err_t err = esp_now_send(g_gateway_mac,
                                      (const uint8_t *)payload,
                                      strlen(payload));
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Sensor TX error: %s", esp_err_to_name(err));
        } else {
            ESP_LOGD(TAG, "Sensor TX %d bytes", (int)strlen(payload));
        }

        vTaskDelay(pdMS_TO_TICKS(1000)); /* 1 Hz */
    }
}

/* ══════════════════════════════════════════════════════════════════
 * WT audio TX task
 * ══════════════════════════════════════════════════════════════════ */

static void audio_tx_task(void *pv)
{
    int16_t samples[AUDIO_PAYLOAD_SAMPLES];
    size_t  bytes_read;

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); /* wait for PTT press */

        ESP_LOGI(TAG, "PTT: streaming to " MACSTR, MAC2STR(s_peer_mac));
        xSemaphoreGive(s_send_sem); /* prime for first frame            */

        while (g_role == ROLE_TRANSMITTING) {
            if (xSemaphoreTake(s_send_sem, pdMS_TO_TICKS(100)) != pdTRUE)
                continue;
            if (g_role != ROLE_TRANSMITTING) break;

            esp_err_t err = i2s_audio_read(samples, sizeof(samples),
                                            &bytes_read);
            if (err != ESP_OK || bytes_read == 0) {
                xSemaphoreGive(s_send_sem);
                continue;
            }
            if (send_packet(EXAMPLE_ESPNOW_DATA_AUDIO,
                            (const uint8_t *)samples, bytes_read) != ESP_OK) {
                ESP_LOGW(TAG, "Audio send failed");
                xSemaphoreGive(s_send_sem);
            }
            /* On success, wt_inject_send_event() gives s_send_sem     */
        }

        xSemaphoreTake(s_send_sem, 0); /* drain leftover token         */
        ESP_LOGI(TAG, "PTT: stream ended");
    }
}

/* ══════════════════════════════════════════════════════════════════
 * WT PTT button task  (10 ms poll, 20 ms debounce)
 * ══════════════════════════════════════════════════════════════════ */

static void button_task(void *pv)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << PTT_BUTTON_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));

    bool       last_level  = true;
    TickType_t last_change = xTaskGetTickCount();

    ESP_LOGI(TAG, "PTT armed on GPIO %d (active-LOW)", PTT_BUTTON_GPIO);

    while (1) {
        bool       level = (bool)gpio_get_level(PTT_BUTTON_GPIO);
        TickType_t now   = xTaskGetTickCount();

        if (level != last_level &&
            (now - last_change) >= pdMS_TO_TICKS(BTN_DEBOUNCE_MS)) {
            last_level  = level;
            last_change = now;

            if (!level) { /* ── pressed ── */
                if (!g_peer_known) {
                    ESP_LOGW(TAG, "PTT ignored – still discovering");
                } else if (g_role == ROLE_IDLE) {
                    ESP_LOGI(TAG, "PTT pressed → TRANSMITTING");
                    g_role = ROLE_TRANSMITTING;
                    send_packet(EXAMPLE_ESPNOW_DATA_CTRL_START, NULL, 0);
                    xTaskNotifyGive(s_audio_tx_handle);
                } else if (g_role == ROLE_RECEIVING) {
                    ESP_LOGW(TAG, "PTT ignored – peer transmitting");
                } else {
                    ESP_LOGW(TAG, "PTT ignored – already transmitting");
                }
            } else { /* ── released ── */
                if (g_role == ROLE_TRANSMITTING) {
                    ESP_LOGI(TAG, "PTT released → IDLE");
                    g_role = ROLE_IDLE;
                    send_packet(EXAMPLE_ESPNOW_DATA_CTRL_STOP, NULL, 0);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ══════════════════════════════════════════════════════════════════
 * Mode-toggle helper: tear down old peer, restart broadcast discovery
 *
 * Called from mode_button_task whenever the device needs to leave its
 * current role and re-enter ROLE_DISCOVERING.  Safe to call from any
 * role including ROLE_TRANSMITTING (it aborts the PTT call first).
 * ══════════════════════════════════════════════════════════════════ */

static void reset_to_discovering(void)
{
    /* ── 1. Abort any active PTT call ──────────────────────────────── */
    if (g_role == ROLE_TRANSMITTING) {
        /* Setting ROLE_IDLE stops the audio_tx_task inner loop.
         * The CTRL_STOP is sent with the old peer MAC which is still
         * valid at this point (removed in step 2 below).              */
        g_role = ROLE_IDLE;
        send_packet(EXAMPLE_ESPNOW_DATA_CTRL_STOP, NULL, 0);
        ESP_LOGI(TAG, "Mode: PTT call aborted");
    }

    /* ── 2. Remove old WT peer from the ESP-NOW peer table ─────────── */
    if (g_peer_known) {
        ESP_LOGI(TAG, "Mode: removing old peer " MACSTR,
                 MAC2STR(s_peer_mac));
        /* Clear g_peer_known FIRST so wt_is_peer_mac() returns false
         * immediately, preventing any stale send_cb from giving the
         * audio semaphore while we clean up.                          */
        g_peer_known = false;
        if (esp_now_is_peer_exist(s_peer_mac)) {
            esp_now_del_peer(s_peer_mac);
        }
        memset(s_peer_mac, 0, ESP_NOW_ETH_ALEN);
    }

    /* ── 3. Reset the discovery send-parameter block ───────────────── */
    s_send_param->broadcast = true;
    s_send_param->state     = 0;
    s_send_param->magic     = esp_random();
    memcpy(s_send_param->dest_mac, s_example_broadcast_mac, ESP_NOW_ETH_ALEN);
    discovery_data_prepare(s_send_param);

    /* ── 4. Enter ROLE_DISCOVERING and fire the first broadcast ─────── *
     * Setting the role before calling esp_now_send ensures that the    *
     * SEND_CB arrives with g_role == ROLE_DISCOVERING so the event     *
     * loop's discovery phase handles it and re-broadcasts continuously. */
    g_role = ROLE_DISCOVERING;

    esp_err_t err = esp_now_send(s_send_param->dest_mac,
                                  s_send_param->buffer,
                                  s_send_param->len);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Mode: re-broadcast failed: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "Mode: discovery restarted (magic=0x%08" PRIx32 ")",
                 s_send_param->magic);
    }
}

/* ══════════════════════════════════════════════════════════════════
 * Mode-toggle button task  (BOOT button, 10 ms poll, 20 ms debounce)
 *
 * A single press cycles the device between two top-level modes:
 *
 *   ROLE_DISCOVERING  →  ROLE_IDLE
 *     Stops the outgoing broadcast stream.  The device enters
 *     sensor-only mode: JSON is forwarded to the gateway at 1 Hz
 *     without requiring a WT peer.
 *
 *   Any other role  →  ROLE_DISCOVERING
 *     Aborts a PTT call if one is in progress, removes the previously
 *     registered WT peer MAC from the ESP-NOW table (so the next
 *     discovery can lock onto a fresh device), and re-starts the
 *     broadcast handshake.
 * ══════════════════════════════════════════════════════════════════ */

static void mode_button_task(void *pv)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << BOOT_BUTTON_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,   /* BOOT button is active-LOW */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));

    bool       last_level  = true;            /* idle = HIGH (active-LOW) */
    TickType_t last_change = xTaskGetTickCount();

    ESP_LOGI(TAG, "Mode button armed on GPIO %d (active-LOW)", BOOT_BUTTON_GPIO);

    while (1) {
        bool       level = (bool)gpio_get_level(BOOT_BUTTON_GPIO);
        TickType_t now   = xTaskGetTickCount();

        if (level != last_level &&
            (now - last_change) >= pdMS_TO_TICKS(BTN_DEBOUNCE_MS)) {
            last_level  = level;
            last_change = now;

            if (!level) { /* ── pressed (LOW) ── */
                if (g_role == ROLE_DISCOVERING) {
                    /* ── DISCOVERING → IDLE (sensor-only, no WT peer) ── */
                    s_send_param->broadcast = false;
                    g_role = ROLE_IDLE;
                    ESP_LOGI(TAG,
                             "Mode button: broadcast stopped → sensor-only"
                             " (no WT peer; press again to re-discover)");
                } else {
                    /* ── IDLE / TRANSMITTING / RECEIVING → DISCOVERING ── */
                    ESP_LOGI(TAG, "Mode button: returning to broadcast discovery");
                    reset_to_discovering();
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}



static void example_espnow_task(void *pvParameter)
{
    example_espnow_send_param_t *send_param =
        (example_espnow_send_param_t *)pvParameter;

    example_espnow_event_t evt;
    uint8_t  recv_state;
    uint16_t recv_seq;
    uint32_t recv_magic;

    /* BUG FIX: the original fixed vTaskDelay(5000) meant that any two
     * devices powered at the same time (e.g. from a common power rail)
     * started broadcasting simultaneously on every attempt – a perpetual
     * collision where neither device ever received the other's frame.
     *
     * The fix adds a random jitter of 0–3000 ms on top of a 2000 ms
     * base delay.  The probability that two independently random values
     * fall within one packet-transmission window (~5 ms) is < 0.2 %,
     * so collisions become rare rather than guaranteed.                 */
    uint32_t jitter_ms = 2000 + (esp_random() % 3000);
    ESP_LOGI(TAG, "Discovery: waiting %lu ms before first broadcast",
             (unsigned long)jitter_ms);
    vTaskDelay(pdMS_TO_TICKS(jitter_ms));

    ESP_LOGI(TAG, "Discovery: broadcast start (magic=0x%08" PRIx32 ")",
             send_param->magic);

    if (esp_now_send(send_param->dest_mac,
                     send_param->buffer, send_param->len) != ESP_OK) {
        ESP_LOGE(TAG, "Initial broadcast failed");
        vTaskDelete(NULL);
        return;
    }

    while (xQueueReceive(s_espnow_queue, &evt, portMAX_DELAY) == pdTRUE) {

        /* ── POST-DISCOVERY: audio / control routing ── */
        if (g_role != ROLE_DISCOVERING) {
            if (evt.id != EXAMPLE_ESPNOW_RECV_CB) continue;

            example_espnow_event_recv_cb_t *rcb = &evt.info.recv_cb;
            if (rcb->data_len < (int)sizeof(example_espnow_data_t)) {
                free(rcb->data);
                continue;
            }

            uint8_t type = ((example_espnow_data_t *)rcb->data)->type;
            switch (type) {

            case EXAMPLE_ESPNOW_DATA_CTRL_START:
                if (g_role == ROLE_IDLE) {
                    ESP_LOGI(TAG, "Peer started TX → RECEIVING");
                    g_role = ROLE_RECEIVING;
                } else {
                    ESP_LOGW(TAG, "CTRL_START in role %d – ignored", g_role);
                }
                break;

            case EXAMPLE_ESPNOW_DATA_CTRL_STOP:
                if (g_role == ROLE_RECEIVING) {
                    ESP_LOGI(TAG, "Peer stopped TX → IDLE");
                    g_role = ROLE_IDLE;
                }
                break;

            case EXAMPLE_ESPNOW_DATA_AUDIO:
                if (g_role == ROLE_RECEIVING) {
                    example_espnow_data_t *pkt =
                        (example_espnow_data_t *)rcb->data;
                    size_t written = 0;
                    i2s_audio_write((const int16_t *)pkt->payload,
                                    AUDIO_PAYLOAD_BYTES, &written);
                    if (written != AUDIO_PAYLOAD_BYTES) {
                        ESP_LOGW(TAG, "I2S write short %u/%u",
                                 (unsigned)written,
                                 (unsigned)AUDIO_PAYLOAD_BYTES);
                    }
                }
                break;

            default:
                ESP_LOGD(TAG, "Unknown WT type %d – ignored", type);
                break;
            }

            free(rcb->data);
            continue;
        }

        /* ── DISCOVERY PHASE ── */
        switch (evt.id) {

        case EXAMPLE_ESPNOW_SEND_CB: {
            example_espnow_event_send_cb_t *scb = &evt.info.send_cb;
            if (!IS_BROADCAST_ADDR(scb->mac_addr) ||
                !send_param->broadcast) break;
            if (send_param->delay > 0)
                vTaskDelay(pdMS_TO_TICKS(send_param->delay));
            ESP_LOGI(TAG, "Discovery: re-broadcast");
            memcpy(send_param->dest_mac, scb->mac_addr, ESP_NOW_ETH_ALEN);
            discovery_data_prepare(send_param);
            esp_now_send(send_param->dest_mac,
                         send_param->buffer, send_param->len);
            break;
        }

        case EXAMPLE_ESPNOW_RECV_CB: {
            example_espnow_event_recv_cb_t *rcb = &evt.info.recv_cb;
            int ret = discovery_data_parse(rcb->data, rcb->data_len,
                                            &recv_state, &recv_seq,
                                            &recv_magic);
            free(rcb->data);
            if (ret != EXAMPLE_ESPNOW_DATA_BROADCAST) break;

            ESP_LOGI(TAG,
                     "Discovery: rx #%u from " MACSTR
                     "  state=%u magic=0x%08" PRIx32,
                     recv_seq, MAC2STR(rcb->mac_addr),
                     recv_state, recv_magic);

            if (!esp_now_is_peer_exist(rcb->mac_addr)) {
                esp_now_peer_info_t *peer = calloc(1, sizeof(*peer));
                if (!peer) { ESP_LOGE(TAG, "Peer alloc fail"); break; }
                peer->channel = CONFIG_ESPNOW_CHANNEL;
                peer->ifidx   = ESPNOW_WIFI_IF;
                peer->encrypt = true;
                memcpy(peer->lmk,       CONFIG_ESPNOW_LMK, ESP_NOW_KEY_LEN);
                memcpy(peer->peer_addr, rcb->mac_addr,     ESP_NOW_ETH_ALEN);
                ESP_ERROR_CHECK(esp_now_add_peer(peer));
                free(peer);
            }

            if (send_param->state == 0) send_param->state = 1;

            if (recv_state == 1 && g_role == ROLE_DISCOVERING) {
                /* ── Step 1 → Step 2: lock in peer, switch to unicast ──
                 *
                 * The peer's MAC has been recorded and an encrypted peer
                 * entry was already added above (encrypt=true, LMK set).
                 * From this point all WT frames are sent unicast to
                 * s_peer_mac over the encrypted channel; broadcast is
                 * suppressed.  espnow_send_task() will start forwarding
                 * sensor JSON to the gateway on the next ROLE_IDLE cycle.
                 * ────────────────────────────────────────────────────── */
                memcpy(s_peer_mac, rcb->mac_addr, ESP_NOW_ETH_ALEN);
                g_peer_known          = true;
                send_param->broadcast = false;   /* stop re-broadcasting  */
                g_role                = ROLE_IDLE;

                ESP_LOGI(TAG,
                         "Discovery complete!"
                         "  Peer MAC registered: " MACSTR
                         "  (encrypted unicast active)"
                         "  Sensor TX will begin."
                         "  Press GPIO %d to transmit.",
                         MAC2STR(s_peer_mac), PTT_BUTTON_GPIO);
            }
            break;
        }

        default:
            ESP_LOGE(TAG, "Unknown event id %d", evt.id);
            break;
        }
    }
}

/* ══════════════════════════════════════════════════════════════════
 * Internal helper: allocate queues/semaphore, add broadcast peer,
 * launch the three WT tasks.  Called by both init entry points.
 * ══════════════════════════════════════════════════════════════════ */

static esp_err_t wt_start_tasks(void)
{
    s_send_sem = xSemaphoreCreateBinary();
    if (!s_send_sem) { ESP_LOGE(TAG, "Semaphore create fail"); return ESP_FAIL; }

    s_espnow_queue = xQueueCreate(ESPNOW_QUEUE_SIZE,
                                   sizeof(example_espnow_event_t));
    if (!s_espnow_queue) {
        vSemaphoreDelete(s_send_sem); s_send_sem = NULL;
        ESP_LOGE(TAG, "Queue create fail");
        return ESP_FAIL;
    }

    /* Broadcast peer (unencrypted, discovery only)                    */
    esp_now_peer_info_t *bcast = calloc(1, sizeof(*bcast));
    if (!bcast) { ESP_LOGE(TAG, "Bcast peer alloc fail"); goto err; }
    bcast->channel = CONFIG_ESPNOW_CHANNEL;
    bcast->ifidx   = ESPNOW_WIFI_IF;
    bcast->encrypt = false;
    memcpy(bcast->peer_addr, s_example_broadcast_mac, ESP_NOW_ETH_ALEN);
    ESP_ERROR_CHECK(esp_now_add_peer(bcast));
    free(bcast);

    /* Discovery send-parameter block                                  */
    example_espnow_send_param_t *sp = calloc(1, sizeof(*sp));
    if (!sp) { ESP_LOGE(TAG, "Send param alloc fail"); goto err; }
    sp->broadcast = true;
    sp->state     = 0;
    sp->magic     = esp_random();
    sp->count     = CONFIG_ESPNOW_SEND_COUNT;
    sp->delay     = CONFIG_ESPNOW_SEND_DELAY;
    sp->len       = sizeof(example_espnow_data_t);
    sp->buffer    = malloc(sizeof(example_espnow_data_t));
    if (!sp->buffer) { free(sp); ESP_LOGE(TAG, "Send buf alloc fail"); goto err; }
    memcpy(sp->dest_mac, s_example_broadcast_mac, ESP_NOW_ETH_ALEN);
    discovery_data_prepare(sp);

    /* Save pointer so mode_button_task can reset the broadcast state   */
    s_send_param = sp;

    /* Priority 6: audio TX; Priority 5: PTT button; Priority 4: event loop
     * Priority 3: mode button (lower than PTT to avoid contention)     */
    xTaskCreate(audio_tx_task,       "audio_tx",   4096, NULL,
                6, &s_audio_tx_handle);
    xTaskCreate(button_task,         "ptt_btn",    2048, NULL, 5, NULL);
    xTaskCreate(example_espnow_task, "espnow_wt",  4096, sp,   4, NULL);
    xTaskCreate(mode_button_task,    "mode_btn",   4096, NULL, 3, NULL);

    return ESP_OK;

err:
    vQueueDelete(s_espnow_queue); s_espnow_queue = NULL;
    vSemaphoreDelete(s_send_sem); s_send_sem     = NULL;
    return ESP_FAIL;
}

/* ══════════════════════════════════════════════════════════════════
 * WiFi init (shared)
 * ══════════════════════════════════════════════════════════════════ */

static void wifi_init_internal(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(ESPNOW_WIFI_MODE));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_ESPNOW_CHANNEL,
                                          WIFI_SECOND_CHAN_NONE));
#if CONFIG_ESPNOW_ENABLE_LONG_RANGE
    ESP_ERROR_CHECK(esp_wifi_set_protocol(
        ESPNOW_WIFI_IF,
        WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G |
        WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR));
#endif
    ESP_LOGI(TAG, "WiFi ready on channel %d", CONFIG_ESPNOW_CHANNEL);
}

void espnow_wifi_init(void) { wifi_init_internal(); }
void example_wifi_init(void) { wifi_init_internal(); } /* compat alias */

/* ══════════════════════════════════════════════════════════════════
 * espnow_init_shared()  –  integrated-build entry point
 *
 * Initialisation order mirrors the state-machine contract:
 *
 *   Step 1 – WT subsystem first
 *            wt_espnow_subsystem_init() adds the unencrypted broadcast
 *            peer and launches the three WT tasks.  The discovery task
 *            immediately begins sending broadcast frames so the two
 *            devices can find each other (ROLE_DISCOVERING).
 *
 *   Step 2 – Gateway peer registration
 *            Once the WT subsystem is running, the sensor gateway is
 *            added as a permanent unicast peer.  No data is sent to it
 *            yet; espnow_send_task() is gated on g_role == ROLE_IDLE,
 *            which is only reached after discovery completes and the
 *            WT peer's MAC has been registered as an encrypted unicast
 *            entry (see example_espnow_task: recv_state == 1 branch).
 *
 *   Step 3 – Mark the layer ready
 *            s_espnow_ready allows espnow_send_task() to progress past
 *            its first guard; the ROLE_IDLE gate then controls actual TX.
 * ══════════════════════════════════════════════════════════════════ */

esp_err_t espnow_init_shared(void)
{
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(unified_send_cb));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(unified_recv_cb));

#if CONFIG_ESPNOW_ENABLE_POWER_SAVE
    ESP_ERROR_CHECK(esp_now_set_wake_window(CONFIG_ESPNOW_WAKE_WINDOW));
    ESP_ERROR_CHECK(esp_wifi_connectionless_module_set_wake_interval(
                        CONFIG_ESPNOW_WAKE_INTERVAL));
#endif

    ESP_ERROR_CHECK(esp_now_set_pmk((uint8_t *)CONFIG_ESPNOW_PMK));

    /* ── Step 1: WT subsystem – starts ROLE_DISCOVERING immediately ── */
    esp_err_t ret = wt_espnow_subsystem_init();
    if (ret != ESP_OK) {
        esp_now_deinit();
        return ret;
    }
    ESP_LOGI(TAG, "WT subsystem started – broadcasting for peer discovery");

    /* ── Step 2: Sensor gateway peer (unicast, unencrypted) ────────── *
     * Registered now so the peer table is ready the moment the WT      *
     * state machine transitions to ROLE_IDLE after discovery.          *
     * espnow_send_task() will not actually transmit until that         *
     * transition happens (g_role == ROLE_IDLE gate).                   */
    esp_now_peer_info_t *gw = calloc(1, sizeof(*gw));
    if (!gw) {
        esp_now_deinit();
        return ESP_ERR_NO_MEM;
    }
    gw->channel = CONFIG_ESPNOW_CHANNEL;
    gw->ifidx   = ESPNOW_WIFI_IF;
    gw->encrypt = false;
    memcpy(gw->peer_addr, g_gateway_mac, ESP_NOW_ETH_ALEN);
    ret = esp_now_add_peer(gw);
    free(gw);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Gateway peer add fail: %s", esp_err_to_name(ret));
        esp_now_deinit();
        return ret;
    }
    ESP_LOGI(TAG, "Gateway peer registered: " MACSTR
             " (TX deferred until WT discovery completes)",
             MAC2STR(g_gateway_mac));

    /* ── Step 3: Allow espnow_send_task() to start polling ─────────── */
    s_espnow_ready = true;
    return ESP_OK;
}

/* ══════════════════════════════════════════════════════════════════
 * wt_espnow_subsystem_init()  –  integrated-build WT entry point
 * ══════════════════════════════════════════════════════════════════ */

esp_err_t wt_espnow_subsystem_init(void)
{
    return wt_start_tasks();
}

/* ══════════════════════════════════════════════════════════════════
 * example_espnow_init()  –  standalone-build entry point (compat)
 * ══════════════════════════════════════════════════════════════════ */

esp_err_t example_espnow_init(void)
{
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(standalone_send_cb));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(standalone_recv_cb));

#if CONFIG_ESPNOW_ENABLE_POWER_SAVE
    ESP_ERROR_CHECK(esp_now_set_wake_window(CONFIG_ESPNOW_WAKE_WINDOW));
    ESP_ERROR_CHECK(esp_wifi_connectionless_module_set_wake_interval(
                        CONFIG_ESPNOW_WAKE_INTERVAL));
#endif

    ESP_ERROR_CHECK(esp_now_set_pmk((uint8_t *)CONFIG_ESPNOW_PMK));
    return wt_start_tasks();
}