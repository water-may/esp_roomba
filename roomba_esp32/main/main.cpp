#include "wifi_ota.hpp"
#include "lidar/lds02rr.hpp"
#include "remote_monitor.hpp"
#include "roomba/roomba.hpp"
#include "server_bridge.hpp"
#include "secrets.hpp"
#include <esp_log.h>

extern "C" void app_main() {
    esp::updater::OtaManager::update_firmware(secrets::kWifiSsid, secrets::kWifiPass, secrets::kOtaUrl);
    esp::monitor::RemoteMonitor::init(secrets::kServerIp, 8890);
    esp::updater::print_current_ip();
    
    auto* vacuum = new esp::roomba::Roomba(UART_NUM_1, GPIO_NUM_25, GPIO_NUM_22, GPIO_NUM_4);    
    vacuum->init();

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
    esp::bridge::init("192.168.178.62", 8888, 8889, 8891, vacuum, lidar);

    lidar->setScanCallback(esp::bridge::udp_ros_publisher);
    lidar->start();

    ESP_LOGI("MAIN", "Robot is fully awake and streaming Wi-Fi packets!");
}