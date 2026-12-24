#pragma once
#include "lidar/lds02rr.hpp"
#include "roomba/roomba.hpp"

/**
 * @file server_bridge.hpp
 * @brief UDP <-> UART bridge between the ESP32 and the ROS 2 host.
 *
 * Port map (listeners are bound in server_bridge.cpp):
 *   8888 ESP -> PC  LiDAR scans        8889 PC -> ESP  OI commands / control strings
 *   8890 PC -> ESP  heartbeat + logs   8891 ESP -> PC  raw Roomba UART bytes
 *   8892 ESP -> PC  1 Hz heartbeat
 */
namespace esp::bridge {

/**
 * @brief Opens the UDP sockets and starts the bridge FreeRTOS tasks.
 *
 * @param server_ip      IPv4 address of the ROS 2 host (dotted quad).
 * @param lidar_port     Destination port for LidarScan datagrams (8888).
 * @param cmd_port       Reserved for the command listener; the listener
 *                       currently binds 8889 unconditionally and ignores this.
 * @param telemetry_port Destination port for raw Roomba UART bytes (8891).
 * @param vacuum         Roomba instance used by the failsafe and SHUTDOWN paths.
 * @param lidar          LiDAR instance stopped on SHUTDOWN.
 */
void init(const char* server_ip, uint16_t lidar_port, uint16_t cmd_port, uint16_t telemetry_port,
          esp::roomba::Roomba* vacuum, esp::lidar::LDS02RR* lidar);

/**
 * @brief LiDAR scan callback: sends one LidarScan struct (1088 bytes) as a single
 *        UDP datagram to @c lidar_port on the configured server IP.
 *
 * @param scan Completed 360-degree scan from LDS02RR::parseFrame().
 */
void udp_ros_publisher(const esp::lidar::LDS02RR::LidarScan& scan);

} // namespace esp::bridge