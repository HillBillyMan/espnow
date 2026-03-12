/*
 * espnow_handle.h  –  Unified ESP-NOW layer: sensor dispatch + walkie-talkie
 *
 * This header covers two tightly coupled responsibilities that must share a
 * single ESP-NOW send/recv callback pair:
 *
 *   1. SENSOR DISPATCH
 *      ─ Registers unified send_cb / recv_cb with ESP-NOW.
 *      ─ Adds the sensor gateway as a permanent unicast peer.
 *      ─ Routes sensor→gateway send confirmations silently (they must not
 *        reach the walkie-talkie audio semaphore).
 *      ─ Routes incoming packets to the WT subsystem or logs them as
 *        sensor-channel traffic.
 *      ─ Provides espnow_send_task(): builds the JSON payload from all
 *        sensor modules and sends it to the gateway at 1 Hz.
 *
 *   2. WALKIE-TALKIE (WT) SUBSYSTEM
 *      ─ Bidirectional push-to-talk (PTT) audio over ESP-NOW.
 *      ─ Discovery phase: broadcast handshake until both peers are found.
 *      ─ PTT phase: GPIO 0 button → stream I2S mic → peer; peer writes
 *        received PCM to the I2S amplifier.
 *
 * Initialisation order (performed by app_main)
 * ─────────────────────────────────────────────
 *   1. example_wifi_init()  OR  the local wifi_init() in main.c
 *   2. espnow_init_shared()   ← registers callbacks, adds gateway peer,
 *                                then calls wt_espnow_subsystem_init()
 *                                internally.
 *
 * Gateway MAC : b8:f8:62:e2:d4:68  (defined in espnow_handle.c)
 */
#ifndef ESPNOW_HANDLE_H
#define ESPNOW_HANDLE_H

#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "nvs_flash.h"
#include "esp_random.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_crc.h"
#include "esp_err.h"

/* ── WiFi mode (driven by Kconfig) ─────────────────────────────────── */
#if CONFIG_ESPNOW_WIFI_MODE_STATION
#  define ESPNOW_WIFI_MODE  WIFI_MODE_STA
#  define ESPNOW_WIFI_IF    ESP_IF_WIFI_STA
#else
#  define ESPNOW_WIFI_MODE  WIFI_MODE_AP
#  define ESPNOW_WIFI_IF    ESP_IF_WIFI_AP
#endif

/* ── Mode-toggle button (BOOT button on ESP32-S3 dev-kits) ─────────── */
/* GPIO_NUM_0 is the on-board BOOT button (active-LOW, internal pull-up).
 * A short press toggles between ROLE_DISCOVERING (broadcast) and
 * ROLE_IDLE (sensor-only).  If a WT peer MAC was already registered it
 * is cleared from the peer table so the next discovery finds a new one. */
#define BOOT_BUTTON_GPIO    GPIO_NUM_0

/* ── Push-to-Talk button ────────────────────────────────────────────── */
/* External PTT button (active-HIGH, internal pull-down).
 * Must be on a different GPIO than BOOT_BUTTON_GPIO.
 * Change to match your hardware wiring.                                 */
#define PTT_BUTTON_GPIO     GPIO_NUM_15

/* ── ESP-NOW tunables ───────────────────────────────────────────────── */
#define ESPNOW_QUEUE_SIZE   8

/* Broadcast address helper – uses s_example_broadcast_mac defined in .c */
extern uint8_t s_example_broadcast_mac[ESP_NOW_ETH_ALEN];
#define IS_BROADCAST_ADDR(addr) \
    (memcmp((addr), s_example_broadcast_mac, ESP_NOW_ETH_ALEN) == 0)

/* Gateway MAC address (sensor JSON destination)                         */
extern uint8_t g_gateway_mac[ESP_NOW_ETH_ALEN];

/* ── Internal event types ───────────────────────────────────────────── */
typedef enum {
    EXAMPLE_ESPNOW_SEND_CB,
    EXAMPLE_ESPNOW_RECV_CB,
} example_espnow_event_id_t;

typedef struct {
    uint8_t               mac_addr[ESP_NOW_ETH_ALEN];
    esp_now_send_status_t status;
} example_espnow_event_send_cb_t;

typedef struct {
    uint8_t  mac_addr[ESP_NOW_ETH_ALEN];
    uint8_t *data;
    int      data_len;
} example_espnow_event_recv_cb_t;

typedef union {
    example_espnow_event_send_cb_t send_cb;
    example_espnow_event_recv_cb_t recv_cb;
} example_espnow_event_info_t;

typedef struct {
    example_espnow_event_id_t   id;
    example_espnow_event_info_t info;
} example_espnow_event_t;

/* ── On-air packet type field ───────────────────────────────────────── */
enum {
    EXAMPLE_ESPNOW_DATA_BROADCAST,    /* discovery handshake            */
    EXAMPLE_ESPNOW_DATA_CTRL_START,   /* PTT: "I am now transmitting"   */
    EXAMPLE_ESPNOW_DATA_CTRL_STOP,    /* PTT: "I stopped"               */
    EXAMPLE_ESPNOW_DATA_AUDIO,        /* raw PCM payload                */
    EXAMPLE_ESPNOW_DATA_MAX,
};

/* ── On-air packet layout ───────────────────────────────────────────── */
typedef struct {
    uint8_t  type;          /* EXAMPLE_ESPNOW_DATA_*                    */
    uint8_t  state;         /* discovery: 0 = not seen peer, 1 = seen   */
    uint16_t seq_num;       /* rolling frame counter                     */
    uint16_t crc;           /* CRC-16 (computed with this field = 0)     */
    uint32_t magic;         /* random tie-breaker for discovery          */
    uint8_t  payload[250];  /* PCM samples (audio) or unused (ctrl)      */
} __attribute__((packed)) example_espnow_data_t;

/* ── Discovery send-parameter block ────────────────────────────────── */
typedef struct {
    bool     broadcast;
    uint8_t  state;
    uint32_t magic;
    uint16_t count;
    uint16_t delay;
    int      len;
    uint8_t *buffer;
    uint8_t  dest_mac[ESP_NOW_ETH_ALEN];
} example_espnow_send_param_t;

/* ══════════════════════════════════════════════════════════════════════
 * Public API – integrated build
 * ══════════════════════════════════════════════════════════════════════ */

/**
 * @brief  Initialise WiFi for ESP-NOW (STA or AP, selected by Kconfig).
 *         Must be called before espnow_init_shared().
 */
void espnow_wifi_init(void);

/**
 * @brief  Initialise the shared ESP-NOW layer for the integrated firmware.
 *
 *         Performs the following steps in order, matching the state-machine
 *         contract (discovery must complete before sensor TX begins):
 *
 *           1. esp_now_init(), register unified send_cb / recv_cb, set PMK.
 *
 *           2. wt_espnow_subsystem_init() — adds the unencrypted broadcast
 *              peer and launches the three WT tasks (audio_tx_task,
 *              button_task, espnow_wt).  The device enters ROLE_DISCOVERING
 *              and immediately begins sending broadcast frames to find the
 *              peer.
 *
 *           3. Adds the sensor gateway as a permanent unicast peer.  No
 *              data is sent to it yet; espnow_send_task() is gated on
 *              g_role == ROLE_IDLE, which is only reached after discovery
 *              handshake succeeds and the WT peer's MAC is registered as
 *              an encrypted unicast entry (LMK set, encrypt = true).
 *
 *           4. Sets the internal s_espnow_ready flag, allowing
 *              espnow_send_task() to begin polling the role state.
 *
 * @return ESP_OK on success.
 */
esp_err_t espnow_init_shared(void);

/**
 * @brief  FreeRTOS task: builds the sensor JSON payload and sends it to
 *         the gateway via ESP-NOW at 1 Hz.
 *
 *         Reads from all sensor modules via their public getter APIs:
 *           i2c_sensors_get_*(), battery_read_*(), gas_sensor_read_ppm(),
 *           relay_is_active().
 *
 *         pvParameter is unused; pass NULL.
 */
void espnow_send_task(void *pvParameter);

/* ══════════════════════════════════════════════════════════════════════
 * Public API – WT injection (called from unified callbacks internally)
 * ══════════════════════════════════════════════════════════════════════ */

/**
 * @brief  Initialise the WT subsystem queues / semaphore and start the
 *         WT tasks (audio_tx_task, button_task, espnow_task).
 *         Assumes ESP-NOW core init is already complete.
 */
esp_err_t wt_espnow_subsystem_init(void);

/**
 * @brief  Forward a send-complete event into the WT event queue / semaphore.
 *         Called by the unified send_cb only for broadcast or WT-peer sends.
 */
void wt_inject_send_event(const esp_now_send_info_t *tx_info,
                           esp_now_send_status_t      status);

/**
 * @brief  Forward a received frame into the WT event queue.
 *         Called by the unified recv_cb for broadcast or WT-sized packets.
 */
void wt_inject_recv_event(const esp_now_recv_info_t *recv_info,
                           const uint8_t *data, int len);

/**
 * @brief  Returns true iff discovery is complete and 'mac' matches the
 *         negotiated WT peer address.  Used by the unified send_cb to
 *         distinguish WT audio sends from sensor→gateway sends.
 */
bool wt_is_peer_mac(const uint8_t *mac);

/* ══════════════════════════════════════════════════════════════════════
 * Public API – standalone / backward-compatible build
 * ══════════════════════════════════════════════════════════════════════ */

/** Standalone WiFi init (identical to espnow_wifi_init, kept for compat). */
void      example_wifi_init(void);

/** Standalone ESP-NOW init: performs full init + WT task launch.           */
esp_err_t example_espnow_init(void);

#endif /* ESPNOW_HANDLE_H */