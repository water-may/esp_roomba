# Configuration

## Network settings

There are three independent places where an IP is configured.

| Where | Symbol / param | Value in repo | Effect |
|---|---|---|---|
| `roomba_esp32/main/secrets.hpp` (git-ignored) | `secrets::kWifiSsid`, `secrets::kWifiPass` | set by user | Wi-Fi STA credentials used by the OTA/Wi-Fi init |
| `roomba_esp32/main/secrets.hpp` | `secrets::kServerIp` | `192.168.178.62` in the local file, `192.168.1.100` in the example | Destination IP for `RemoteMonitor` log UDP |
| `roomba_esp32/main/secrets.hpp` | `secrets::kOtaUrl` | `http://<server-ip>:7777/roomba.bin` | OTA image URL fetched on every boot |
| `roomba_esp32/main/main.cpp` | `secrets::kServerIp` argument to `bridge::init()` | reads `secrets.hpp` | Destination IP for UDP 8888/8891/8892 and the heartbeat |
| `roomba_ws/src/roomba_driver/roomba_driver/udp_bridge.py` | ROS parameter `esp_ip` | `192.168.178.71` | Destination for commands (8889) and heartbeat (8890) |
| `roomba_core/roomba_core/udp_bridge.py` | ROS parameter `esp_ip` | `192.168.178.71` (duplicate file) | same |

Port assignment is hardcoded in both halves — see `PROTOCOL.md`. The PC does not need to be told its own address: the ESP32 firmware holds it.

### Changing the IP

1. Firmware: set `secrets::kServerIp` in `secrets.hpp`, rebuild and flash or push over OTA. It drives the UDP destination, the log target and the OTA URL host.
2. PC: `ros2 param set /udp_bridge esp_ip <ip>` or pass the parameter in the launch file. `udp_bridge` also adopts the source IP of any packet arriving on UDP 8888 or 8892.

### Wi-Fi / OTA-related build config

From `roomba_esp32/sdkconfig.defaults` and the generated `sdkconfig`:

- `CONFIG_IDF_TARGET="esp32"`, `CONFIG_ESPTOOLPY_FLASHSIZE="4MB"`
- `CONFIG_PARTITION_TABLE_TWO_OTA=y`
- `CONFIG_OTA_ALLOW_HTTP=y`, `CONFIG_ESP_HTTPS_OTA_ALLOW_HTTP=y`
- `CONFIG_ESP_CONSOLE_UART_NUM=0`, baud 115200, `CONFIG_ESPTOOLPY_MONITOR_BAUD=115200`
- `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ=160`, `CONFIG_COMPILER_OPTIMIZATION_DEBUG=y`

## Physical constants

| Constant | Value | Location(s) |
|---|---|---|
| Wheelbase | **235.0 mm** (0.235 m) | `hardware_node.py` (cmd_vel mixing), `odometry_node.py` `WHEELBASE_M` — unified per Roomba OI spec |
| Wheel diameter | 0.072 m | `odometry_node.py` `WHEEL_DIAMETER_M` |
| Counts per revolution | 508.8 | `odometry_node.py` `COUNTS_PER_REV` |
| Meters per count | `pi * 0.072 / 508.8` | derived in `odometry_node.py` |
| Max wheel speed | ±500 mm/s | clamp in `hardware_node.py`, `roomba_driver.py`, `wanderer.py` |
| `/cmd_vel` timeout (deadman) | 0.5 s | `hardware_node.py`, `roomba_driver.py`, `wanderer.py` |
| Drive command rate | 10 Hz | `create_timer(0.1, _send_drive)` |
| Query rate | 5 Hz, stale-buffer flush 0.4 s, buffer max 512 B | `hardware_node.py`, `roomba_driver.py` |
| OI baud | 115200 8N1 (matching `m_baud_rate` default) | `roomba.hpp`, `roomba.cpp` |
| LiDAR baud / PWM | 115200 8N1, 10 kHz, 11-bit, duty 0.65 | `lds02rr.cpp`, `main.cpp` |
| Failsafe timeout / poll | 3000 ms / 200 ms | `server_bridge.cpp` |
| Robot radius | 0.175 m local, 0.170 m global | `nav2_slam_params.yaml`; URDF cylinder r=0.17 |
| Laser TF offset | x=0.1, z=0.08 | `bringup.launch.py` |
| Scan range | 0.15 m .. 8.0 m, 360 bins | `udp_bridge.py`, both slam configs |

The active `roomba_driver` nodes both use the OI spec wheelbase of 235 mm (`hardware_node.py` for `/cmd_vel` mixing, `odometry_node.py` `WHEELBASE_M = 0.235`). Legacy `roomba_core/roomba_driver.py` still uses 233.0 mm and `wanderer.py` 235.0 mm; ignore them unless you run the legacy package.

`udp_bridge` also has a `scan_frame` ROS parameter (default `laser_frame`); `bringup.launch.py` sets it explicitly. The `esp_ip` parameter is described above.

### Calibration parameters

- `roomba_core/roomba_driver.py` declares `dist_scale = -8.1` and `angle_scale = 1.0`. Only `angle_scale` is read; distance is hardcoded as `d_mm * -1 / 1000`. `wanderer.py` (`odom_calibrator`) is the tool that measures both ratios from `/cmd_vel` vs raw packets 19/20 and prints `m_per_unit` and `angle_scale`, but `m_per_unit` has no parameter to land in.
- `odometry_node.py` (active) has no calibration parameters; it derives motion from encoder counts 43/44 with the constants above.

## SLAM configuration

`slam_toolbox` params, two files exist:

- `roomba_driver/config/slam_toolbox_params.yaml` (used by `bringup.launch.py`)
- `roomba_core/config/slam_params.yaml` (used by `autonomy.launch.py`)

Both: `mode: mapping`, `odom_frame: odom`, `map_frame: map`, `base_frame: base_footprint`, `scan_topic: /scan`, `use_sim_time: false`, `resolution: 0.05`, `max_laser_range: 8.0`, `solver_plugin: solver_plugins::CeresSolver`, `stack_size_to_use: 40000000`, loop closing enabled. Differences:

| Parameter | roomba_driver | roomba_core |
|---|---|---|
| `map_update_interval` | 1.0 | 2.0 |
| `minimum_time_interval` | 0.5 | 0.2 |
| `minimum_travel_distance` | 0.15 | 0.3 |
| `minimum_travel_heading` | 0.15 | 0.3 |
| `scan_buffer_maximum_scan_distance` | 10.0 | 8.0 |
| `enable_interactive_mode` | true | false |
| `minimum_laser_range` | (default) | 0.15 |
| penalty block (distance/angle variance, search offsets) | absent | present |

The `roomba_core` file explicitly notes that `map_file_name` / `map_start_pose` / `map_start_at_dock` are deliberately unset so mapping always starts fresh.

## Nav2 configuration

`roomba_core/config/nav2_params.yaml` — complete reference set (not loaded by any launch file as written).

`roomba_driver/config/nav2_slam_params.yaml` — untracked copy with two machine-specific overrides:

- `bt_navigator.default_nav_to_pose_bt_xml` and `default_nav_through_poses_bt_xml` point at
  `/home/nugas/.local/share/mamba/envs/ros2_env/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml`
- `plugin_lib_names` omits `nav2_assisted_teleop_action_bt_node` and `nav2_goal_updated_controller_bt_node` compared with the `roomba_core` copy.

`bringup.launch.py` defaults `nav2_params_file` to `roomba_driver/config/nav2_params.yaml`, which **does not exist**; pass `nav2_params_file:=.../nav2_slam_params.yaml` or rename the file.

Key Nav2 values (in `nav2_slam_params.yaml` unless noted):

| Area | Setting |
|---|---|
| Frames | `global_frame: map`, `robot_base_frame: base_footprint`, `odom_topic: /odom` |
| Controller | `controller_frequency: 5.0`, DWB `max_vel_x: 0.22`, `max_vel_theta: 0.9`, `acc_lim_x: 0.4`, `sim_time: 1.5`, 10×20 samples |
| Goal checker | `xy_goal_tolerance: 0.2`, `yaw_goal_tolerance: 0.2` |
| Progress checker | `required_movement_radius: 0.1`, `movement_time_allowance: 10.0` |
| Local costmap | 4×4 m rolling, `global_frame: odom`, `robot_radius: 0.175`, obstacle + inflation, inflation_radius 0.05 |
| Global costmap | `global_frame: map`, `robot_radius: 0.170`, static + obstacle + inflation, inflation_radius 0.25, `track_unknown_space: true` |
| Planner | `nav2_navfn_planner/NavfnPlanner`, `use_astar: false`, `allow_unknown: true`, tolerance 0.25 |
| Behaviors | spin, backup, drive_on_heading, wait |
| Velocity smoother | `max_velocity: [0.30, 0.0, 1.0]`, `max_accel: [2.5, 0.0, 3.2]`, `feedback: OPEN_LOOP` |

Note the local costmap (`0.175` m) and global costmap (`0.170` m) use different robot radii, and the velocity smoother cap (0.30 m/s) is above the DWB cap (0.22 m/s), so DWB is the binding limit.

## Other config files

- `roomba_ws/roomba.urdf` — base_footprint -> base_link fixed joint; cylinder r=0.17, h=0.09 at z=0.045; red front marker box at (0.12, 0, 0.095). No laser link (comes from the launch file), no inertial.
- `roomba_esp32/.vscode/settings.json` — `idf.port=/dev/ttyUSB0`, `idf.flashType=UART`, clangd at `/home/nugas/.espressif/tools/esp-clang/...`, `--compile-commands-dir=/home/nugas/roomba/build` (stale path; the build dir is `roomba_esp32/build`).
- `roomba_esp32/.clangd` — removes `-f*` and `-m*` compile flags.
