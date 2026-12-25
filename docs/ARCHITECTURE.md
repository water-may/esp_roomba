# Architecture

Target robot: Roomba 806 (per `README.md`). Two cooperating halves in one repo:

- `roomba_esp32/` — ESP-IDF C++ firmware running on an ESP32. Bridges the Roomba OI serial link and an LDS-02RR LiDAR onto Wi-Fi/UDP.
- `roomba_ws/` — ROS 2 workspace on a PC. Speaks UDP to the ESP32 and exposes standard ROS 2 topics/services plus TF, SLAM and Nav2.

## Active vs legacy packages

- **Active:** `roomba_ws/src/roomba_driver` — split architecture (`udp_bridge` + `hardware_node` + `odometry_node`) launched by `roomba_driver/launch/bringup.launch.py`.
- **Legacy / deprecated:** `roomba_ws/src/roomba_core` — monolithic earlier iteration (`udp_bridge` duplicate, single `roomba_driver` node doing OI + odometry, plus `wanderer` calibration tool and `clean_tracker`). Launched by `roomba_core/launch/autonomy.launch.py`, which has SLAM/Nav2/tracker blocks commented out. Its `setup.py` also declares `fake_roomba` and `odom_spy` entry points whose source files no longer exist. Both packages register the same `/roomba/*` service names, so only one set of nodes can run at a time.

## System diagram

```mermaid
flowchart LR
    subgraph ROBOT["Roomba 806"]
        OI["OI serial port<br/>115200 8N1"]
        LIDAR["LDS-02RR LiDAR<br/>115200 8N1 + PWM motor"]
    end

    subgraph ESP["ESP32 - ESP-IDF firmware (roomba_esp32/main)"]
        WAKE["BRC pin<br/>GPIO4 open-drain"]
        R1["UART1<br/>TX=GPIO25, RX=GPIO22"]
        R2["UART2<br/>RX=GPIO12, PWM=GPIO13"]
        BRIDGE["server_bridge.cpp<br/>FreeRTOS tasks"]
        LDS["lds02rr.cpp<br/>47-byte parser to LidarScan"]
        OTA["wifi_ota.hpp<br/>Wi-Fi STA + HTTPS OTA"]
        MON["remote_monitor.hpp<br/>ESP_LOG to UDP"]
    end

    subgraph PC["PC - ROS 2 (roomba_ws)"]
        UDP["udp_bridge<br/>node"]
        HW["hardware_node<br/>node"]
        ODOM["odometry_node<br/>node"]
        SLAM["slam_toolbox<br/>(mapping)"]
        NAV2["Nav2 navigation_launch.py"]
    end

    OI <-->|"UART1"| R1
    LIDAR -->|"UART2 RX"| R2
    R2 -->|"PWM duty 0.65"| LIDAR
    WAKE -->|"500 ms low pulse"| OI
    R1 <--> BRIDGE
    R2 --> LDS
    LDS --> BRIDGE
    BRIDGE -->|"UDP 8888 LiDAR<br/>UDP 8891 telemetry<br/>UDP 8892 heartbeat 0xFE"| UDP
    UDP -->|"UDP 8889 commands<br/>UDP 8890 heartbeat 0xFF"| BRIDGE
    OTA -.->|"HTTP OTA :7777/roomba.bin"| PC
    MON -.->|"UDP 8890 log text"| PC

    UDP -->|"/scan"| SLAM
    UDP -->|"/scan"| NAV2
    UDP -->|"/roomba/raw_reply"| HW
    HW -->|"/roomba/send_oi srv"| UDP
    HW -->|"/roomba/encoders"| ODOM
    NAV2 -->|"/cmd_vel"| HW
    ODOM -->|"/odom + TF odom to base_footprint"| SLAM
    ODOM -->|"/odom"| NAV2
```

## ESP32 firmware layout

Entry point `main/main.cpp` (`app_main`), in order:

1. `esp::updater::OtaManager::update_firmware(secrets::kWifiSsid, secrets::kWifiPass, secrets::kOtaUrl)` — runs synchronously on the main task before anything else; leaves Wi-Fi STA associated for the later UDP traffic. Waits up to 15 s for an IP, then returns without network so the robot still boots.
2. `esp::monitor::RemoteMonitor::init(secrets::kServerIp, 8890)` — installs a `vprintf` hook so every `ESP_LOG*` line is also sent as a UDP datagram.
3. `esp::updater::print_current_ip()`.
4. `new esp::roomba::Roomba(UART_NUM_1, GPIO_NUM_25, GPIO_NUM_22, GPIO_NUM_4); vacuum->init();` — configures BRC, UART1, then `wake()`, `start()` (128), `safeMode()` (131).
5. `new esp::lidar::LDS02RR(lidar_cfg)` with UART2, RX GPIO12, TX unused, PWM GPIO13, 115200, duty 0.65.
6. `esp::bridge::init(secrets::kServerIp, 8888, 8889, 8891, vacuum, lidar)` — stores the command port, creates sockets and starts the five bridge tasks.
7. `lidar->setScanCallback(esp::bridge::udp_ros_publisher); lidar->start();`

### FreeRTOS tasks

| Task | Created in | Stack | Priority | Behaviour |
|---|---|---|---|---|
| `cmd_listener` | `server_bridge.cpp` | 4096 | 5 | `recvfrom` on the command port passed to `init()` (8889 from `main.cpp`, 1 s recv timeout). Handles `REBOOT` (`esp_restart`) and `SHUTDOWN` (lidar stop, Roomba `powerDown`, `esp_deep_sleep_start`), otherwise writes payload bytes to UART1. Drops commands while `s_in_failsafe` is set. Marks server alive on every packet. |
| `hb_listener` | `server_bridge.cpp` | 4096 | 5 | `recvfrom` on UDP 8890, payload ignored, marks server alive. |
| `telemetry_out` | `server_bridge.cpp` | 4096 | 4 | `uart_read_bytes(UART_NUM_1, ..., 20 ms)` and forwards raw bytes to UDP 8891. |
| `hb_sender` | `server_bridge.cpp` | 4096 | 3 | Sends one byte `0xFE` to UDP 8892 every 1000 ms. |
| `failsafe` | `server_bridge.cpp` | 4096 | 2 | Polls every 200 ms, see state machine below. |
| `lds02rr_reader` | `lds02rr.cpp` `start()` | 4096 | `configMAX_PRIORITIES - 2` | Pinned to core 1; UART event queue -> `processDataChunk` -> `parseFrame` -> callback. |

`wifi_ota.hpp` creates no tasks: Wi-Fi init, the `IP_EVENT_STA_GOT_IP` handler (sets an event-group bit), the 15 s association timeout (`WIFI_CONNECT_TIMEOUT_MS`) and the OTA download all run in `app_main` context. The LiDAR task is the only one pinned to a core.

### Failsafe state machine

`server_bridge.cpp`. `s_last_server_ms` is refreshed by any packet on UDP 8889 (command listener) or 8890 (heartbeat listener); it is initialised to `now_ms()` in `init()`, giving a 3 s grace window at boot.

```mermaid
stateDiagram-v2
    [*] --> NORMAL
    NORMAL --> NORMAL : since <= 3000 ms
    NORMAL --> FAILSAFE : since > 3000 ms / Roomba.stop() (DriveDirect 0,0) / s_in_failsafe = true
    FAILSAFE --> FAILSAFE : since > 3000 ms / commands dropped in cmd_listener
    FAILSAFE --> NORMAL : since <= 3000 ms / wake() + start() + safeMode() / s_in_failsafe = false
```

Constants: `TIMEOUT_MS = 3000`, poll period 200 ms, stop-to-flag delay 50 ms. Note the working tree currently recovers into `safeMode()` (131), not `fullMode()` (132), while the Python driver initialises the Roomba into FULL (132).

## UDP contract (firmware view)

| Port | Direction | Payload |
|---|---|---|
| 8888 | ESP -> PC | `LidarScan` struct (1088 bytes) per callback |
| 8889 | PC -> ESP | raw OI bytes, or ASCII `REBOOT` (6 B) / `SHUTDOWN` (8 B) |
| 8890 | PC -> ESP | heartbeat, any payload (PC sends `0xFF` every 200 ms); ESP also sends its log text to PC:8890 |
| 8891 | ESP -> PC | raw Roomba UART bytes (<= 256 B per datagram) |
| 8892 | ESP -> PC | 1 byte `0xFE`, 1 Hz |

All five listeners/senders use the ports given to `bridge::init()` for 8888 (LiDAR), 8889 (commands) and 8891 (telemetry); only 8890 (heartbeat/list int) and 8892 (ESP heartbeat) are literals inside `server_bridge.cpp`.

## ROS 2 graph (active `roomba_driver` package)

```mermaid
flowchart TB
    subgraph BRIDGE["udp_bridge node"]
        B1["/scan pub<br/>/roomba/raw_reply pub<br/>/roomba/send_oi srv"]
    end
    subgraph HW["hardware_node node"]
        H1["/cmd_vel sub<br/>/roomba/raw_reply sub<br/>/roomba/bumper pub<br/>/roomba/encoders pub<br/>18 services"]
    end
    subgraph ODOM["odometry_node node"]
        O1["/roomba/encoders sub<br/>/odom pub<br/>TF odom to base_footprint"]
    end
    B1 -->|"/roomba/raw_reply"| H1
    H1 -->|"/roomba/send_oi"| B1
    H1 -->|"/roomba/encoders"| O1
    NAV["Nav2"] -->|"/cmd_vel"| H1
    B1 -->|"/scan"| SLAM["slam_toolbox mapping"]
    B1 -->|"/scan"| NAV
    O1 -->|"/odom"| SLAM
    O1 -->|"/odom"| NAV
```

### Topics

| Topic | Type | Publisher | Subscriber |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | udp_bridge | slam_toolbox, Nav2 costmaps |
| `/roomba/raw_reply` | `std_msgs/UInt8MultiArray` | udp_bridge | hardware_node |
| `/roomba/encoders` | `std_msgs/Int32MultiArray` | hardware_node | odometry_node |
| `/roomba/bumper` | `roomba_interfaces/BumpState` | hardware_node | (none in repo) |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 / teleop | hardware_node |
| `/odom` | `nav_msgs/Odometry` | odometry_node | slam_toolbox, Nav2 |
| `/cleaned_path` | `nav_msgs/Path` | clean_tracker (legacy) | (none in repo) |

### Services (provided by `hardware_node`, forwarded over UDP 8889)

Trigger: `/roomba/start`, `/roomba/reset`, `/roomba/stop_oi`, `/roomba/safe`, `/roomba/full`, `/roomba/power_down`, `/roomba/clean`, `/roomba/max`, `/roomba/spot`, `/roomba/dock`, `/roomba/play_song`.
Typed: `/roomba/drive` (Drive), `/roomba/drive_direct` (DriveDirect), `/roomba/motors` (Motors), `/roomba/leds` (LEDs), `/roomba/song` (Song), `/roomba/set_datetime` (SetDayTime), `/roomba/send_raw` (SendOI).
`udp_bridge` provides `/roomba/send_oi` (SendOI), the transport used by every service above.

### TF tree

```text
map ──(slam_toolbox)──> odom ──(odometry_node, 5 Hz on encoder packets)──> base_footprint
                                                     │
                                       (static_transform_publisher in bringup.launch.py)
                                                     v
                                 base_link ──(static, x=0.1 z=0.08)──> laser_frame
```

- `odom -> base_footprint`: dynamic, published by `odometry_node` on every encoder reply — the only publisher of this edge.
- `base_footprint -> base_link`: static identity, published only by `bringup.launch.py` (`base_footprint_to_base_link`). `udp_bridge` publishes no TF.
- `base_link -> laser_frame`: static (0.1, 0, 0.08), published only by `bringup.launch.py`. `LaserScan.header.frame_id` is `laser_frame` (the `udp_bridge` `scan_frame` parameter, default `laser_frame`).
- `robot_state_publisher` from `roomba.urdf` is only started by the legacy `autonomy.launch.py`, not by `bringup.launch.py`.
