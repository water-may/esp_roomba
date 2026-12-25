#include "server_bridge.hpp"
#include <lwip/sockets.h>
#include <esp_log.h>
#include <cstring>
#include "esp_system.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"

/**
 * @file server_bridge.cpp
 * @brief UDP <-> UART bridge, heartbeat and dead-man failsafe for the ESP32.
 *
 * Owns every socket on the device side:
 *   8889 (RX, commands)  8890 (RX, heartbeat/log sink)
 *   8888 (TX, LiDAR)     8891 (TX, Roomba telemetry)   8892 (TX, 1 Hz heartbeat)
 *
 * Five FreeRTOS tasks run for the lifetime of the firmware (see init()).
 * The Roomba is stopped if no packet arrives from the host for 3 s.
 */

static const char* TAG = "BRIDGE";

namespace esp::bridge {

static int s_lidar_sock     = -1;
static int s_telemetry_sock = -1;
static int s_heartbeat_sock = -1;
static uint16_t s_cmd_port  = 8889; // set from bridge::init(); bound by command_listener_task

static struct sockaddr_in s_lidar_addr     = {};
static struct sockaddr_in s_telemetry_addr = {};
static struct sockaddr_in s_heartbeat_addr = {};

static esp::roomba::Roomba* s_vacuum = nullptr;
static esp::lidar::LDS02RR* s_lidar  = nullptr;

/* Timestamp (ms, tick-based) of the last packet received from the host, and the
 * latched failsafe state. Only written by the listener tasks / failsafe task. */
static volatile uint32_t s_last_server_ms = 0;
static volatile bool     s_in_failsafe    = false;

/** @brief Milliseconds since boot, derived from the FreeRTOS tick counter. */
static inline uint32_t now_ms() {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/** @brief Marks the host as alive; called for every packet on 8889 or 8890. */
static inline void note_server_alive() {
    s_last_server_ms = now_ms();
}

/**
 * @brief Forwards everything the Roomba sends on UART1 to the host as UDP telemetry.
 *
 * Reads with a 20 ms timeout so the task blocks cheaply when the Roomba is idle;
 * each read becomes one datagram on @c telemetry_port (8891).
 */
// send everything you got from roomba to the ros node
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

/**
 * @brief Receives commands on UDP 8889 and forwards them to the Roomba UART.
 *
 * Two ASCII control strings are intercepted before forwarding:
 *   - "REBOOT"   (6 bytes) -> esp_restart() after 500 ms
 *   - "SHUTDOWN" (8 bytes) -> stop LiDAR, Roomba powerDown(), deep sleep
 * Anything else is written verbatim to UART1. Commands are dropped while the
 * failsafe is latched (the Roomba is being held stopped).
 *
 * @note The socket binds the port passed to init() as @p cmd_port (default
 *       caller passes 8889).
 */
// listens command over udp and forwards to roomba
static void command_listener_task(void* pv) {
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    struct sockaddr_in addr = {};
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(s_cmd_port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(sock, (struct sockaddr*)&addr, sizeof(addr));

    /* 1 s receive timeout keeps the loop responsive without a busy wait. */
    struct timeval tv = {};
    tv.tv_sec  = 1;
    tv.tv_usec = 0;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    ESP_LOGI(TAG, "Command listener on UDP %u", (unsigned)s_cmd_port);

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

        
        if (s_in_failsafe) continue;

      
        uart_write_bytes(UART_NUM_1, (const char*)rx_buffer, len);
    }
}


/**
 * @brief Listens on UDP 8890 purely to refresh the host-alive timestamp.
 *
 * The payload is ignored; any datagram (the host sends 0xFF every 200 ms) is
 * treated as a heartbeat.
 */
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


/**
 * @brief Sends a 1 Hz liveness beacon (single byte 0xFE) to UDP 8892.
 *
 * The host uses the source address of these datagrams to learn/confirm the
 * ESP32's IP.
 */
static void heartbeat_sender_task(void* pv) {
    uint8_t hb = 0xFE; // arbitrary non-zero marker byte; not a protocol field
    ESP_LOGI(TAG, "Heartbeat sender to UDP 8892 @ 1 Hz");
    while (true) {
        sendto(s_heartbeat_sock, &hb, 1, 0,
               (struct sockaddr*)&s_heartbeat_addr, sizeof(s_heartbeat_addr));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}


/**
 * @brief Dead-man switch: stops the Roomba if the host goes silent for 3 s.
 *
 * Polls every 200 ms. When the silence exceeds TIMEOUT_MS the Roomba is
 * commanded to a stop (Drive Direct 0,0) and commands are ignored until the
 * next packet arrives; on recovery the OI is re-initialised with wake(),
 * start() and safeMode(). The 50 ms delay between stop and latching gives the
 * UART write time to flush.
 */
static void failsafe_task(void* pv) {
    /* 3000 ms without any packet on 8889/8890 = host gone. */
    const uint32_t TIMEOUT_MS = 3000;
    while (true) {
        uint32_t since = now_ms() - s_last_server_ms;

        if (!s_in_failsafe && since > TIMEOUT_MS) {
            ESP_LOGE(TAG, "FAILSAFE: no server for %u ms — stopping + powering down", since);
            if (s_vacuum) {
                s_vacuum->stop();
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            s_in_failsafe = true;
        }
        else if (s_in_failsafe && since <= TIMEOUT_MS) {
            ESP_LOGI(TAG, "RECOVERY: server back — waking Roomba");
            if (s_vacuum) {
                s_vacuum->wake();       // BRC pulse
                s_vacuum->start();      
                s_vacuum->safeMode();   
            }
            s_in_failsafe = false;
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/**
 * @brief Initialises UDP sockets and starts the five bridge tasks.
 *
 * Allocates three unconnected send sockets (LiDAR 8888, telemetry 8891,
 * heartbeat 8892), stores @p cmd_port for the command listener to bind, and
 * records @p vacuum / @p lidar for the failsafe and SHUTDOWN paths. The
 * host-alive timestamp is seeded to now(), giving a 3 s grace window before
 * the failsafe can fire.
 */
void init(const char* server_ip,
          uint16_t lidar_port,
          uint16_t cmd_port,
          uint16_t telemetry_port,
          esp::roomba::Roomba* vacuum,
          esp::lidar::LDS02RR* lidar) {

    s_vacuum = vacuum;
    s_lidar  = lidar;
    s_cmd_port = cmd_port;

    s_last_server_ms = now_ms();   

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

/** @brief LiDAR scan callback: one 1088-byte LidarScan struct per UDP datagram. */
void udp_ros_publisher(const esp::lidar::LDS02RR::LidarScan& scan) {
    if (s_lidar_sock < 0) return;
    sendto(s_lidar_sock, &scan, sizeof(esp::lidar::LDS02RR::LidarScan), 0,
           (struct sockaddr*)&s_lidar_addr, sizeof(s_lidar_addr));
}

} // namespace esp::bridge