#include "server_bridge.hpp"
#include <lwip/sockets.h>
#include <esp_log.h>
#include <cstring>
#include "esp_system.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"

static const char* TAG = "BRIDGE";

namespace esp::bridge {

static int s_lidar_sock     = -1;
static int s_telemetry_sock = -1;
static int s_heartbeat_sock = -1;

static struct sockaddr_in s_lidar_addr     = {};
static struct sockaddr_in s_telemetry_addr = {};
static struct sockaddr_in s_heartbeat_addr = {};

static esp::roomba::Roomba* s_vacuum = nullptr;
static esp::lidar::LDS02RR* s_lidar  = nullptr;

static volatile uint32_t s_last_server_ms = 0;
static volatile bool     s_in_failsafe    = false;

static inline uint32_t now_ms() {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}
static inline void note_server_alive() {
    s_last_server_ms = now_ms();
}

// ------------------------------------------------------------------
// Roomba -> Server  (telemetry) — transparent byte forwarder
// ------------------------------------------------------------------
static void roomba_telemetry_task(void* pv) {
    uint8_t rx_buffer[256];
    while (true) {
        int len = uart_read_bytes(UART_NUM_1, rx_buffer, sizeof(rx_buffer),
                                  pdMS_TO_TICKS(20));
        if (len > 0) {
            sendto(s_telemetry_sock, rx_buffer, len, 0,
                   (struct sockaddr*)&s_telemetry_addr, sizeof(s_telemetry_addr));
        }
    }
}

// ------------------------------------------------------------------
// Server -> Roomba  (commands) — transparent byte forwarder
// ------------------------------------------------------------------
static void command_listener_task(void* pv) {
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    struct sockaddr_in addr = {};
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(8889);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(sock, (struct sockaddr*)&addr, sizeof(addr));

    struct timeval tv = {};
    tv.tv_sec  = 1;
    tv.tv_usec = 0;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    ESP_LOGI(TAG, "Command listener on UDP 8889");

    uint8_t rx_buffer[128];
    while (true) {
        int len = recvfrom(sock, rx_buffer, sizeof(rx_buffer), 0, nullptr, nullptr);
        if (len <= 0) continue;

        note_server_alive();

        // Control strings (not forwarded to Roomba)
        if (len == 6 && memcmp(rx_buffer, "REBOOT", 6) == 0) {
            ESP_LOGW(TAG, "REBOOT");
            vTaskDelay(pdMS_TO_TICKS(500));
            esp_restart();
        }
        if (len == 8 && memcmp(rx_buffer, "SHUTDOWN", 8) == 0) {
            ESP_LOGW(TAG, "SHUTDOWN");
            if (s_lidar)  s_lidar->stop();
            if (s_vacuum) s_vacuum->powerDown();
            vTaskDelay(pdMS_TO_TICKS(500));
            esp_deep_sleep_start();
        }

        // While failsafe is active the Roomba is asleep — drop commands
        // until the recovery path wakes it back up.
        if (s_in_failsafe) continue;

        // Transparent forward
        uart_write_bytes(UART_NUM_1, (const char*)rx_buffer, len);
    }
}

// ------------------------------------------------------------------
// Heartbeat receiver — server -> ESP on 8890
// ------------------------------------------------------------------
static void heartbeat_listener_task(void* pv) {
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    struct sockaddr_in addr = {};
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(8890);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(sock, (struct sockaddr*)&addr, sizeof(addr));

    struct timeval tv = {};
    tv.tv_sec  = 1;
    tv.tv_usec = 0;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    ESP_LOGI(TAG, "Heartbeat listener on UDP 8890");

    uint8_t rx[8];
    while (true) {
        int len = recvfrom(sock, rx, sizeof(rx), 0, nullptr, nullptr);
        if (len > 0) note_server_alive();
        // payload ignored; presence of a packet is the signal
    }
}

// ------------------------------------------------------------------
// Heartbeat sender — ESP -> server on 8892, 1 Hz, one byte 0xFE
// ------------------------------------------------------------------
static void heartbeat_sender_task(void* pv) {
    uint8_t hb = 0xFE;
    ESP_LOGI(TAG, "Heartbeat sender to UDP 8892 @ 1 Hz");
    while (true) {
        sendto(s_heartbeat_sock, &hb, 1, 0,
               (struct sockaddr*)&s_heartbeat_addr, sizeof(s_heartbeat_addr));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ------------------------------------------------------------------
// Failsafe watchdog — 200 ms tick
// ------------------------------------------------------------------
static void failsafe_task(void* pv) {
    const uint32_t TIMEOUT_MS = 3000;
    while (true) {
        uint32_t since = now_ms() - s_last_server_ms;

        if (!s_in_failsafe && since > TIMEOUT_MS) {
            ESP_LOGE(TAG, "FAILSAFE: no server for %u ms — stopping + powering down", since);
            if (s_vacuum) {
                s_vacuum->stop();
                vTaskDelay(pdMS_TO_TICKS(50));
                // s_vacuum->dock();
                // s_vacuum->powerDown();
            }
            s_in_failsafe = true;
        }
        else if (s_in_failsafe && since <= TIMEOUT_MS) {
            ESP_LOGI(TAG, "RECOVERY: server back — waking Roomba");
            if (s_vacuum) {
                s_vacuum->wake();       // BRC pulse
                s_vacuum->start();      // [128]
                s_vacuum->fullMode();   // [132]
            }
            s_in_failsafe = false;
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void init(const char* server_ip,
          uint16_t lidar_port,
          uint16_t cmd_port,
          uint16_t telemetry_port,
          esp::roomba::Roomba* vacuum,
          esp::lidar::LDS02RR* lidar) {

    s_vacuum = vacuum;
    s_lidar  = lidar;

    s_last_server_ms = now_ms();   // grace window at boot

    s_lidar_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    s_lidar_addr.sin_family      = AF_INET;
    s_lidar_addr.sin_addr.s_addr = inet_addr(server_ip);
    s_lidar_addr.sin_port        = htons(lidar_port);

    s_telemetry_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    s_telemetry_addr.sin_family      = AF_INET;
    s_telemetry_addr.sin_addr.s_addr = inet_addr(server_ip);
    s_telemetry_addr.sin_port        = htons(telemetry_port);

    s_heartbeat_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    s_heartbeat_addr.sin_family      = AF_INET;
    s_heartbeat_addr.sin_addr.s_addr = inet_addr(server_ip);
    s_heartbeat_addr.sin_port        = htons(8892);

    xTaskCreate(command_listener_task,   "cmd_listener",  4096, nullptr, 5, nullptr);
    xTaskCreate(heartbeat_listener_task, "hb_listener",   4096, nullptr, 5, nullptr);
    xTaskCreate(roomba_telemetry_task,   "telemetry_out", 4096, nullptr, 4, nullptr);
    xTaskCreate(heartbeat_sender_task,   "hb_sender",     4096, nullptr, 3, nullptr);
    xTaskCreate(failsafe_task,           "failsafe",      4096, nullptr, 2, nullptr);
}

void udp_ros_publisher(const esp::lidar::LDS02RR::LidarScan& scan) {
    if (s_lidar_sock < 0) return;
    sendto(s_lidar_sock, &scan, sizeof(esp::lidar::LDS02RR::LidarScan), 0,
           (struct sockaddr*)&s_lidar_addr, sizeof(s_lidar_addr));
}

} // namespace esp::bridge