/**
 * ESP32 CRTP-over-UDP Receiver -> SBUS Output
 * ============================================
 * ESP-IDF native implementation (no Arduino)
 *
 * Receives CRTP packets from ESP-Drone iOS app over WiFi/UDP,
 * decodes Roll/Pitch/Yaw/Thrust, and outputs SBUS serial signal
 * to F4DC Betaflight flight controller.
 *
 * Wiring:
 *   ESP32 GPIO13 (UART2 TX) -> F4DC SBUS pad  (inverted signal)
 *   ESP32 GND               -> F4DC GND
 *
 * iOS App:
 *   Connect phone to WiFi "kishon's-drone" / "00000000"
 *   App connects to 192.168.43.42:2390
 *
 * Build:
 *   idf.py build
 *   idf.py -p /dev/ttyUSB0 flash monitor
 */

#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "driver/uart.h"
#include "driver/gpio.h"

// ============================================================
// CONFIG
// ============================================================
#define WIFI_SSID "kishon's-drone"
#define WIFI_PASS "00000000"
#define WIFI_AP_IP "192.168.43.42"
#define WIFI_AP_GW "192.168.43.42"
#define WIFI_AP_NETMASK "255.255.255.0"
#define WIFI_MAX_CLIENTS 4

#define UDP_PORT 2390
#define UDP_BUF_SIZE 64

#define SBUS_UART_NUM UART_NUM_2
#define SBUS_TX_PIN GPIO_NUM_13
#define SBUS_RX_PIN GPIO_NUM_16 // unused but required
#define SBUS_BAUD 100000
#define SBUS_FRAME_SIZE 25
#define SBUS_NUM_CH 16
#define SBUS_CH_MIN 172
#define SBUS_CH_MAX 1811
#define SBUS_CH_MID 992
#define SBUS_INTERVAL_MS 10 // 100Hz

#define CRTP_PORT_COMMANDER 0x03
#define CRTP_PORT_ARM       0x05
#define CRTP_PORT_PING 0x0F
#define FAILSAFE_MS 500
#define STATUS_INTERVAL_MS 5000

// ============================================================
// LOGGING TAGS
// ============================================================
static const char *TAG_SYS = "SYS";
static const char *TAG_WIFI = "WIFI";
static const char *TAG_UDP = "UDP";
static const char *TAG_CRTP = "CRTP";
static const char *TAG_SBUS = "SBUS";
static const char *TAG_FS = "FAILSAFE";

// ============================================================
// SHARED SETPOINT (protected by mutex)
// ============================================================
typedef struct
{
    float roll;      // -30.0  to +30.0  degrees
    float pitch;     // -30.0  to +30.0  degrees
    float yaw;       // -200.0 to +200.0 deg/s
    uint16_t thrust; // 0 to 60000
} setpoint_t;

static setpoint_t g_setpoint = {0};
static SemaphoreHandle_t g_setpoint_mutex = NULL;
static volatile int64_t g_last_cmd_us = 0; // esp_timer_get_time()
static volatile bool g_app_connected = false;
static volatile uint32_t g_cmd_count = 0;
static volatile uint32_t g_unk_count = 0;
static volatile bool g_failsafe = true;
static volatile bool g_armed = false;

// SBUS frame buffer
static uint8_t g_sbus_frame[SBUS_FRAME_SIZE];
static uint16_t g_sbus_ch[SBUS_NUM_CH];

// ============================================================
// HELPERS
// ============================================================

/** Clamp float to [min, max] */
static inline float clampf(float v, float mn, float mx)
{
    if (v < mn)
        return mn;
    if (v > mx)
        return mx;
    return v;
}

/** Map float from [inMin,inMax] to SBUS range [SBUS_CH_MIN, SBUS_CH_MAX] */
static uint16_t float_to_sbus(float val, float in_min, float in_max)
{
    float ratio = (val - in_min) / (in_max - in_min);
    float out = ratio * (SBUS_CH_MAX - SBUS_CH_MIN) + SBUS_CH_MIN;
    out = clampf(out, SBUS_CH_MIN, SBUS_CH_MAX);
    return (uint16_t)out;
}

// ============================================================
// SBUS FRAME BUILDER
// ============================================================
/**
 * Packs 16 x 11-bit channels into a 25-byte SBUS frame.
 * SBUS frame format:
 *   [0]      = 0x0F  (start byte)
 *   [1..22]  = 16 channels packed as 11-bit values
 *   [23]     = flags byte (0x00 = no failsafe/lost frame)
 *   [24]     = 0x00  (end byte)
 */
static void build_sbus_frame(uint16_t ch[SBUS_NUM_CH], uint8_t frame[SBUS_FRAME_SIZE])
{
    memset(frame, 0, SBUS_FRAME_SIZE);
    frame[0] = 0x0F;

    frame[1] = (ch[0] & 0xFF);
    frame[2] = ((ch[0] >> 8) & 0x07) | ((ch[1] << 3) & 0xF8);
    frame[3] = ((ch[1] >> 5) & 0x3F) | ((ch[2] << 6) & 0xC0);
    frame[4] = ((ch[2] >> 2) & 0xFF);
    frame[5] = ((ch[2] >> 10) & 0x01) | ((ch[3] << 1) & 0xFE);
    frame[6] = ((ch[3] >> 7) & 0x0F) | ((ch[4] << 4) & 0xF0);
    frame[7] = ((ch[4] >> 4) & 0x7F) | ((ch[5] << 7) & 0x80);
    frame[8] = ((ch[5] >> 1) & 0xFF);
    frame[9] = ((ch[5] >> 9) & 0x03) | ((ch[6] << 2) & 0xFC);
    frame[10] = ((ch[6] >> 6) & 0x1F) | ((ch[7] << 5) & 0xE0);
    frame[11] = ((ch[7] >> 3) & 0xFF);
    frame[12] = (ch[8] & 0xFF);
    frame[13] = ((ch[8] >> 8) & 0x07) | ((ch[9] << 3) & 0xF8);
    frame[14] = ((ch[9] >> 5) & 0x3F) | ((ch[10] << 6) & 0xC0);
    frame[15] = ((ch[10] >> 2) & 0xFF);
    frame[16] = ((ch[10] >> 10) & 0x01) | ((ch[11] << 1) & 0xFE);
    frame[17] = ((ch[11] >> 7) & 0x0F) | ((ch[12] << 4) & 0xF0);
    frame[18] = ((ch[12] >> 4) & 0x7F) | ((ch[13] << 7) & 0x80);
    frame[19] = ((ch[13] >> 1) & 0xFF);
    frame[20] = ((ch[13] >> 9) & 0x03) | ((ch[14] << 2) & 0xFC);
    frame[21] = ((ch[14] >> 6) & 0x1F) | ((ch[15] << 5) & 0xE0);
    frame[22] = ((ch[15] >> 3) & 0xFF);

    frame[23] = 0x00; // flags: no failsafe, no lost frame
    frame[24] = 0x00; // end byte
}

// ============================================================
// SBUS TASK — runs at 100Hz, sends SBUS frame over UART2
// ============================================================
static void sbus_task(void *arg)
{
    ESP_LOGI(TAG_SBUS, "Task started — GPIO%d, %d baud, 8E2, inverted",
             SBUS_TX_PIN, SBUS_BAUD);

    int64_t last_log_us = 0;

    while (1)
    {
        setpoint_t sp;

        // Check failsafe
        int64_t now_us = esp_timer_get_time();
        int64_t age_ms = (now_us - g_last_cmd_us) / 1000;
        bool failsafe = (age_ms > FAILSAFE_MS) || (g_last_cmd_us == 0);

        if (failsafe != g_failsafe)
        {
            g_failsafe = failsafe;
            if (failsafe)
            {
                g_armed = false;
                ESP_LOGW(TAG_FS, "ACTIVE — no CMD for %lld ms, throttle zeroed, DISARMED", age_ms);
            }
            else
            {
                ESP_LOGI(TAG_FS, "CLEARED — signal restored");
            }
        }

        if (failsafe)
        {
            sp.roll = sp.pitch = sp.yaw = 0.0f;
            sp.thrust = 0;
        }
        else
        {
            xSemaphoreTake(g_setpoint_mutex, portMAX_DELAY);
            sp = g_setpoint;
            xSemaphoreGive(g_setpoint_mutex);
        }

        // Map setpoint to SBUS channels
        g_sbus_ch[0] = float_to_sbus(sp.roll, -30.0f, 30.0f);           // CH1 Roll
        g_sbus_ch[1] = float_to_sbus(sp.pitch, -30.0f, 30.0f);          // CH2 Pitch
        g_sbus_ch[2] = float_to_sbus((float)sp.thrust, 0.0f, 60000.0f); // CH3 Throttle
        g_sbus_ch[3] = float_to_sbus(sp.yaw, -200.0f, 200.0f);          // CH4 Yaw
        g_sbus_ch[4] = g_armed ? SBUS_CH_MAX : SBUS_CH_MIN;             // CH5 ARM — controlled by explicit arm command

        for (int i = 5; i < SBUS_NUM_CH; i++)
        {
            g_sbus_ch[i] = SBUS_CH_MID;
        }

        build_sbus_frame(g_sbus_ch, g_sbus_frame);
        uart_write_bytes(SBUS_UART_NUM, (const char *)g_sbus_frame, SBUS_FRAME_SIZE);

        // Log SBUS frame every 2 seconds
        if (now_us - last_log_us >= 2000000)
        {
            last_log_us = now_us;
            ESP_LOGD(TAG_SBUS, "CH1(Roll):%4d CH2(Pitch):%4d CH3(Thr):%4d CH4(Yaw):%4d CH5(Arm):%4d",
                     g_sbus_ch[0], g_sbus_ch[1], g_sbus_ch[2], g_sbus_ch[3], g_sbus_ch[4]);
            ESP_LOGD(TAG_SBUS, "Frame: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X "
                               "%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
                     g_sbus_frame[0], g_sbus_frame[1], g_sbus_frame[2], g_sbus_frame[3],
                     g_sbus_frame[4], g_sbus_frame[5], g_sbus_frame[6], g_sbus_frame[7],
                     g_sbus_frame[8], g_sbus_frame[9], g_sbus_frame[10], g_sbus_frame[11],
                     g_sbus_frame[12], g_sbus_frame[13], g_sbus_frame[14], g_sbus_frame[15],
                     g_sbus_frame[16], g_sbus_frame[17], g_sbus_frame[18], g_sbus_frame[19],
                     g_sbus_frame[20], g_sbus_frame[21], g_sbus_frame[22], g_sbus_frame[23],
                     g_sbus_frame[24]);
        }

        vTaskDelay(pdMS_TO_TICKS(SBUS_INTERVAL_MS));
    }
}

// ============================================================
// CRTP PACKET HANDLER
// ============================================================
/**
 * Sends a minimal reply UDP packet back to the app.
 * This is needed to keep the iOS app "connected".
 */
static void send_reply(int sock, struct sockaddr_in *remote, uint8_t header)
{
    uint8_t reply[2] = {header, (uint8_t)(header % 256)};
    sendto(sock, reply, sizeof(reply), 0,
           (struct sockaddr *)remote, sizeof(*remote));
}

/**
 * Parse and handle one CRTP UDP packet.
 */
static void handle_packet(int sock, uint8_t *buf, int len,
                          struct sockaddr_in *remote)
{
    if (len < 2)
    {
        ESP_LOGW(TAG_UDP, "Ignored short packet (%d bytes)", len);
        return;
    }

    // Log raw bytes on first packet or every 5s
    static int64_t last_raw_log = 0;
    static bool first_pkt = true;
    int64_t now = esp_timer_get_time();
    if (first_pkt || now - last_raw_log >= 5000000)
    {
        last_raw_log = now;
        first_pkt = false;
        char hex[128] = {0};
        int hlen = len < 16 ? len : 16;
        for (int i = 0; i < hlen; i++)
        {
            snprintf(hex + i * 3, 4, "%02X ", buf[i]);
        }
        ESP_LOGI(TAG_UDP, "From %s:%d  len=%d  raw: %s%s",
                 inet_ntoa(remote->sin_addr), ntohs(remote->sin_port),
                 len, hex, len > 16 ? "..." : "");
    }

    // Detect cflib-style size-prefixed packet
    int offset = (buf[0] == (uint8_t)(len - 2)) ? 1 : 0;
    uint8_t header = buf[offset];
    uint8_t port = (header >> 4) & 0x0F;
    uint8_t channel = header & 0x03;
    int data_len = len - offset - 1;

    // ── PING / null packet ────────────────────────────────────
    if (port == CRTP_PORT_PING || header == 0xFF)
    {
        ESP_LOGI(TAG_CRTP, "PING  header=0x%02X -> echoing back", header);
        if (!g_app_connected)
        {
            g_app_connected = true;
            g_armed = true;
            ESP_LOGI(TAG_CRTP, "=== iOS app CONNECTED — CH5 armed ===");
        }
        send_reply(sock, remote, header);
        return;
    }

    // ── COMMANDER packet (port 3, ch 0) ──────────────────────
    if (port == CRTP_PORT_COMMANDER && channel == 0x00)
    {
        uint8_t *data = buf + offset + 1;
        if (data_len >= 14)
        {
            if (!g_app_connected)
            {
                g_app_connected = true;
                g_armed = true;
                ESP_LOGI(TAG_CRTP, "=== iOS app CONNECTED — CH5 armed ===");
            }

            setpoint_t sp;
            memcpy(&sp.roll, data + 0, 4);
            memcpy(&sp.pitch, data + 4, 4);
            memcpy(&sp.yaw, data + 8, 4);
            memcpy(&sp.thrust, data + 12, 2);

            xSemaphoreTake(g_setpoint_mutex, portMAX_DELAY);
            g_setpoint = sp;
            xSemaphoreGive(g_setpoint_mutex);

            g_last_cmd_us = esp_timer_get_time();
            g_cmd_count++;

            ESP_LOGI(TAG_CRTP, "#%lu  Roll:%+6.2f  Pitch:%+6.2f  Yaw:%+7.2f  Thrust:%5u",
                     g_cmd_count, sp.roll, sp.pitch, sp.yaw, sp.thrust);
        }
        else
        {
            ESP_LOGW(TAG_CRTP, "Commander packet too short: %d bytes (need 14)", data_len);
        }
        send_reply(sock, remote, header);
        return;
    }

    // ── ARM packet (port 5, ch 0): data[0]=0x01 arm, 0x00 disarm ─
    if (port == CRTP_PORT_ARM && channel == 0x00)
    {
        uint8_t *data = buf + offset + 1;
        if (data_len >= 1)
        {
            bool arm = (data[0] == 0x01);
            g_armed = arm;
            ESP_LOGI(TAG_CRTP, "ARM command received: %s", arm ? "ARM" : "DISARM");
        }
        send_reply(sock, remote, header);
        return;
    }

    // ── Unknown port ──────────────────────────────────────────
    g_unk_count++;
    ESP_LOGD(TAG_CRTP, "Unknown port=0x%X ch=0x%X dataLen=%d (total: %lu)",
             port, channel, data_len, g_unk_count);
    send_reply(sock, remote, header);
}

// ============================================================
// UDP TASK — listens for incoming CRTP packets
// ============================================================
static void udp_task(void *arg)
{
    ESP_LOGI(TAG_UDP, "Task started — binding to port %d", UDP_PORT);

    // Create UDP socket
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0)
    {
        ESP_LOGE(TAG_UDP, "socket() failed: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }

    // Bind to UDP_PORT on all interfaces
    struct sockaddr_in local = {
        .sin_family = AF_INET,
        .sin_port = htons(UDP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (struct sockaddr *)&local, sizeof(local)) < 0)
    {
        ESP_LOGE(TAG_UDP, "bind() failed: errno %d", errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    // Set receive timeout (100ms) so we don't block forever
    struct timeval timeout = {.tv_sec = 0, .tv_usec = 100000};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

    ESP_LOGI(TAG_UDP, "Listening on UDP port %d", UDP_PORT);

    uint8_t buf[UDP_BUF_SIZE];
    struct sockaddr_in remote;
    socklen_t remote_len = sizeof(remote);

    // Status report timer
    int64_t last_status_us = 0;

    while (1)
    {
        int len = recvfrom(sock, buf, sizeof(buf), 0,
                           (struct sockaddr *)&remote, &remote_len);
        if (len > 0)
        {
            handle_packet(sock, buf, len, &remote);
        }

        // Periodic status log every STATUS_INTERVAL_MS
        int64_t now = esp_timer_get_time();
        if (now - last_status_us >= (int64_t)STATUS_INTERVAL_MS * 1000)
        {
            last_status_us = now;
            int64_t age_ms = (now - g_last_cmd_us) / 1000;

            setpoint_t sp;
            xSemaphoreTake(g_setpoint_mutex, portMAX_DELAY);
            sp = g_setpoint;
            xSemaphoreGive(g_setpoint_mutex);

            ESP_LOGI(TAG_SYS, "-------- STATUS --------");
            ESP_LOGI(TAG_SYS, "App connected : %s", g_app_connected ? "YES" : "NO");
            ESP_LOGI(TAG_SYS, "CMD packets   : %lu", g_cmd_count);
            ESP_LOGI(TAG_SYS, "Unknown pkts  : %lu", g_unk_count);
            ESP_LOGI(TAG_SYS, "Last CMD age  : %lld ms", g_last_cmd_us ? age_ms : -1);
            ESP_LOGI(TAG_SYS, "Failsafe      : %s", g_failsafe ? "ACTIVE" : "OK");
            ESP_LOGI(TAG_SYS, "Roll:%-+7.2f Pitch:%-+7.2f Yaw:%-+8.2f Thrust:%u",
                     sp.roll, sp.pitch, sp.yaw, sp.thrust);
            ESP_LOGI(TAG_SYS, "SBUS CH1:%4d CH2:%4d CH3:%4d CH4:%4d CH5:%4d",
                     g_sbus_ch[0], g_sbus_ch[1], g_sbus_ch[2],
                     g_sbus_ch[3], g_sbus_ch[4]);
            ESP_LOGI(TAG_SYS, "Free heap     : %lu bytes", esp_get_free_heap_size());
            ESP_LOGI(TAG_SYS, "Uptime        : %lld s", now / 1000000);
            ESP_LOGI(TAG_SYS, "------------------------");
        }
    }

    close(sock);
    vTaskDelete(NULL);
}

// ============================================================
// WIFI EVENT HANDLER
// ============================================================
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT)
    {
        if (event_id == WIFI_EVENT_AP_STACONNECTED)
        {
            wifi_event_ap_staconnected_t *e = event_data;
            ESP_LOGI(TAG_WIFI, "Client connected    MAC: %02X:%02X:%02X:%02X:%02X:%02X  AID: %d",
                     e->mac[0], e->mac[1], e->mac[2],
                     e->mac[3], e->mac[4], e->mac[5], e->aid);
        }
        else if (event_id == WIFI_EVENT_AP_STADISCONNECTED)
        {
            wifi_event_ap_stadisconnected_t *e = event_data;
            ESP_LOGW(TAG_WIFI, "Client disconnected MAC: %02X:%02X:%02X:%02X:%02X:%02X  AID: %d",
                     e->mac[0], e->mac[1], e->mac[2],
                     e->mac[3], e->mac[4], e->mac[5], e->aid);
            g_app_connected = false;
            g_armed = false;
            ESP_LOGW(TAG_WIFI, "iOS app marked as disconnected — CH5 disarmed");
        }
    }
}

// ============================================================
// WIFI INIT — Access Point mode
// ============================================================
static void wifi_init_ap(void)
{
    ESP_LOGI(TAG_WIFI, "Initializing WiFi Access Point...");

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_t *ap_netif = esp_netif_create_default_wifi_ap();

    // Set static IP
    ESP_ERROR_CHECK(esp_netif_dhcps_stop(ap_netif));
    esp_netif_ip_info_t ip_info;
    ip4addr_aton(WIFI_AP_IP, (ip4_addr_t *)&ip_info.ip);
    ip4addr_aton(WIFI_AP_GW, (ip4_addr_t *)&ip_info.gw);
    ip4addr_aton(WIFI_AP_NETMASK, (ip4_addr_t *)&ip_info.netmask);
    ESP_ERROR_CHECK(esp_netif_set_ip_info(ap_netif, &ip_info));
    ESP_ERROR_CHECK(esp_netif_dhcps_start(ap_netif));

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = WIFI_SSID,
            .ssid_len = strlen(WIFI_SSID),
            .password = WIFI_PASS,
            .max_connection = WIFI_MAX_CLIENTS,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .channel = 6,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG_WIFI, "AP ready!  SSID: \"%s\"  Pass: \"%s\"  IP: %s  Ch: %d",
             WIFI_SSID, WIFI_PASS, WIFI_AP_IP, wifi_config.ap.channel);
}

// ============================================================
// SBUS UART INIT
// ============================================================
static void sbus_uart_init(void)
{
    // SBUS requires: 100000 baud, 8 data bits, Even parity, 2 stop bits, INVERTED
    uart_config_t uart_cfg = {
        .baud_rate = SBUS_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_EVEN,
        .stop_bits = UART_STOP_BITS_2,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(SBUS_UART_NUM, 256, 256, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(SBUS_UART_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(SBUS_UART_NUM,
                                 SBUS_TX_PIN, SBUS_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // INVERT TX signal — SBUS is an inverted UART signal
    ESP_ERROR_CHECK(uart_set_line_inverse(SBUS_UART_NUM, UART_SIGNAL_TXD_INV));

    ESP_LOGI(TAG_SBUS, "UART%d init — TX=GPIO%d  %d baud  8E2  TX-Inverted",
             SBUS_UART_NUM, SBUS_TX_PIN, SBUS_BAUD);
}

// ============================================================
// APP MAIN
// ============================================================
void app_main(void)
{
    ESP_LOGI(TAG_SYS, "========================================");
    ESP_LOGI(TAG_SYS, "  ESP32 CRTP->SBUS Bridge  v1.0 (IDF)");
    ESP_LOGI(TAG_SYS, "========================================");
    ESP_LOGI(TAG_SYS, "IDF version : %s", esp_get_idf_version());
    ESP_LOGI(TAG_SYS, "CPU freq    : %d MHz", CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
    ESP_LOGI(TAG_SYS, "Free heap   : %lu B", esp_get_free_heap_size());

    // NVS (required by WiFi)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG_SYS, "NVS flash erase required — erasing...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_LOGI(TAG_SYS, "NVS initialized");

    // Mutex for setpoint access
    g_setpoint_mutex = xSemaphoreCreateMutex();
    configASSERT(g_setpoint_mutex != NULL);

    // Init SBUS UART
    sbus_uart_init();

    // Init WiFi AP
    wifi_init_ap();

    // Start tasks
    // SBUS task: high priority, pinned to core 1
    xTaskCreatePinnedToCore(sbus_task, "sbus_task", 4096, NULL, 5, NULL, 1);
    ESP_LOGI(TAG_SYS, "SBUS task started (core 1, priority 5)");

    // UDP task: medium priority, pinned to core 0
    xTaskCreatePinnedToCore(udp_task, "udp_task", 8192, NULL, 4, NULL, 0);
    ESP_LOGI(TAG_SYS, "UDP task started  (core 0, priority 4)");

    ESP_LOGI(TAG_SYS, "----------------------------------------");
    ESP_LOGI(TAG_SYS, "Connect phone WiFi to: %s", WIFI_SSID);
    ESP_LOGI(TAG_SYS, "Open ESP-Drone iOS app and fly!");
    ESP_LOGI(TAG_SYS, "----------------------------------------");
}