#pragma once
#include "lidar/lds02rr.hpp"
#include "roomba/roomba.hpp"

namespace esp::bridge {

// Initialize the UDP sockets and start the command and telemetry tasks
void init(const char* server_ip, uint16_t lidar_port, uint16_t cmd_port, uint16_t telemetry_port,
          esp::roomba::Roomba* vacuum, esp::lidar::LDS02RR* lidar);

// LiDAR callback to publish binary frames over Wi-Fi
void udp_ros_publisher(const esp::lidar::LDS02RR::LidarScan& scan);

} // namespace esp::bridge