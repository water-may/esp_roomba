#include "wifi_ota.hpp"
#include "lidar/lds02rr.hpp"
#include "remote_monitor.hpp"
#include "roomba/roomba.hpp"
#include "server_bridge.hpp"
#include "secrets.hpp"
#include <esp_log.h>

/**
 * @file main.cpp
 * @brief Firmware entry point for the ESP32 Roomba bridge.
 *
 * Boot order is deliberate: bring up Wi-Fi + OTA first, redirect logs to UDP,
 * then initialise the Roomba OI UART, the LDS-02RR LiDAR and the UDP bridge.
 * Pin choices below override the defaults declared in the Roomba and LDS02RR
 * headers; secrets.hpp supplies Wi-Fi credentials, server IP and OTA URL.
 */

extern "C" void app_main() {
    /* Wi-Fi connect + OTA check; blocks until an IP is obtained. */
    esp::updater::OtaManager::update_firmware(secrets::kWifiSsid, secrets::kWifiPass, secrets::kOtaUrl);
    /* Mirror every ESP_LOG line over UDP to kServerIp:8890. */
    esp::monitor::RemoteMonitor::init(secrets::kServerIp, 8890);
    esp::updater::print_current_ip();
    
    /* Roomba OI on UART1: TX=GPIO25, RX=GPIO22, BRC wake line on GPIO4. */
    auto* vacuum = new esp::roomba::Roomba(UART_NUM_1, GPIO_NUM_25, GPIO_NUM_22, GPIO_NUM_4);    
    vacuum->init();

    /* LDS-02RR on UART2: data in on GPIO12, TX unused, motor PWM on GPIO13. */
    esp::lidar::LDS02RR::Config lidar_cfg{
        .uart_port    = UART_NUM_2,
        .rx_pin       = GPIO_NUM_12,         
        .tx_pin       = GPIO_NUM_NC,        
        .pwm_pin      = GPIO_NUM_13,         
        .baud_rate    = 115200,             
        .default_duty = 0.65f
    };
    auto* lidar = new esp::lidar::LDS02RR(lidar_cfg);

    // Init bridge: Server IP, LiDAR Port, Command Port, Roomba Telemetry Port
    esp::bridge::init(secrets::kServerIp, 8888, 8889, 8891, vacuum, lidar);

    lidar->setScanCallback(esp::bridge::udp_ros_publisher);
    lidar->start();

    ESP_LOGI("MAIN", "Robot is fully awake and streaming Wi-Fi packets!");
}