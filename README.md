# esp_roomba

Control a Roomba 806 from ROS 2 by bridging its Open Interface (OI) serial port and an LDS-02RR scanning LiDAR through an ESP32. The ESP32 firmware speaks UDP to a ROS 2 workspace on a PC, which publishes `/scan` and `/odom`, builds a map with `slam_toolbox`, and can drive the robot with Nav2.

## Architecture

```
Roomba 806 --UART1/BRC--> ESP32 (ESP-IDF)  <--UDP 8888-8892-->  PC: ROS 2 (roomba_driver)
LDS-02RR  --UART2/PWM-->        |
```

- `roomba_esp32/` — ESP-IDF firmware: Roomba OI commands, LDS-02RR parser, UDP bridge, heartbeat + 3 s failsafe, boot-time OTA.
- `roomba_ws/src/roomba_driver/` — active ROS 2 package: `udp_bridge` (transport), `hardware_node` (OI protocol + services), `odometry_node` (encoders -> `/odom` + TF).
- `roomba_ws/src/roomba_interfaces/` — srv/msg definitions used by the driver.

## Quick start

### 1. ESP32 firmware

```bash
cd roomba_esp32/main
cp secrets.example.hpp secrets.hpp      # then fill in Wi-Fi SSID/password, server IP, OTA URL

cd ..
idf.py set-target esp32                 # once; requires ESP-IDF v6.0.1 and IDF_PATH set
idf.py build flash
idf.py -p /dev/ttyUSB0 monitor
```

Note: `main.cpp` passes the server IP to `bridge::init()` as a literal — update it alongside `secrets::kServerIp` if your PC's address differs.

### 2. ROS 2 nodes

```bash
cd roomba_ws
colcon build --symlink-install
source install/setup.bash

# ESP32 IP defaults to 192.168.178.71; override if needed
ros2 launch roomba_driver bringup.launch.py use_nav2:=false
```

Nav2 needs a params file: the launch default (`roomba_driver/config/nav2_params.yaml`) does not exist. Pass the real file once you have it, e.g. `nav2_params_file:=.../config/nav2_slam_params.yaml` (untracked), or start with `use_slam:=true use_nav2:=false` and bring Nav2 up separately.

## Documentation

| Doc | Contents |
|---|---|
| [Architecture](docs/ARCHITECTURE.md) | System diagram, FreeRTOS tasks, failsafe state machine, ROS 2 graph, TF tree |
| [Hardware](docs/HARDWARE.md) | ESP32 pinout, GPIO12 strapping caveat, power/level-shifting/Mini-DIN notes |
| [Protocol](docs/PROTOCOL.md) | UDP port map, Roomba OI opcodes, Query List replies, LDS-02RR frame format |
| [Setup and Build](docs/SETUP_AND_BUILD.md) | ESP-IDF build/flash/OTA, colcon build, launch and verification steps |
| [Configuration](docs/CONFIGURATION.md) | Network/IP settings, physical constants, SLAM and Nav2 parameters |
| [Troubleshooting](docs/TROUBLESHOOTING.md) | Missing `secrets.hpp`, Wi-Fi/OTA hang, GPIO12 boot, UDP IP mismatch, TF issues |

## Legacy package

`roomba_ws/src/roomba_core` is the earlier monolithic implementation (single `roomba_driver` node, duplicated `udp_bridge`, plus `wanderer` and `clean_tracker`). It is deprecated in favor of `roomba_driver`; the two register the same `/roomba/*` services and must not be run together.
