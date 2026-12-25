# Setup and Build

Two independent builds: ESP-IDF firmware (ESP32) and a ROS 2 workspace (PC).

## Prerequisites

| Component | Version / evidence |
|---|---|
| ESP-IDF | v6.0.1 — `.vscode/settings.json` has `"idf.currentSetup": "/home/nugas/.espressif/v6.0.1/esp-idf"`; target `esp32` |
| Xtensa toolchain | esp-15.2.0_20251204 (`.vscode/c_cpp_properties.json`) |
| Dev board / port | `/dev/ttyUSB0`, OpenOCD board `esp32-wrover-kit-3.3v.cfg` (`.vscode/settings.json`) |
| ROS 2 | Python 3.12 (`.pyc` suffixes `cpython-312` in `roomba_ws`); packages `rclpy`, `slam_toolbox`, `nav2_bringup`, `nav2_*` (imported by launch files) |
| Docker alternative | `.devcontainer/Dockerfile` — `FROM espressif/idf:latest`, runs `/opt/esp/entrypoint.sh`, installs `udev` |

The `.devcontainer` is named "ESP-IDF QEMU" but contains no QEMU invocation; it only supplies the IDF image.

## 1. Firmware: secrets

`roomba_esp32/main/secrets.hpp` is git-ignored and is **not** in the repository. Create it from the template:

```bash
cd roomba_esp32/main
cp secrets.example.hpp secrets.hpp
# edit: kWifiSsid, kWifiPass, kServerIp, kOtaUrl
```

`secrets.hpp` defines four `inline constexpr const char*` values in `namespace secrets`:

```cpp
kWifiSsid = "REPLACE_WITH_WIFI_SSID";
kWifiPass = "REPLACE_WITH_WIFI_PASSWORD";
kServerIp = "192.168.1.100";
kOtaUrl   = "http://192.168.1.100:7777/roomba.bin";
```

Note: `main.cpp` passes `secrets::kServerIp` to `esp::bridge::init()`, so the UDP destination and the log/OTA target come from the same `secrets.hpp` value.

## 2. Firmware: build and flash

From `roomba_esp32/`:

```bash
idf.py set-target esp32      # only needed once; sdkconfig already has CONFIG_IDF_TARGET="esp32"
idf.py build
idf.py -p /dev/ttyUSB0 flash
idf.py -p /dev/ttyUSB0 monitor
```

`sdkconfig.defaults` is applied on a fresh `sdkconfig` and sets:

```
CONFIG_ESPTOOLPY_MONITOR_BAUD=115200
CONFIG_PARTITION_TABLE_TWO_OTA=y
CONFIG_OTA_ALLOW_HTTP=y
CONFIG_ESP_HTTPS_OTA_ALLOW_HTTP=y
```

The existing `sdkconfig` (ignored, on disk) has `CONFIG_ESPTOOLPY_FLASHSIZE="4MB"`, console UART0 @ 115200, CPU 160 MHz, optimization = debug. `sdkconfig.old` is the same except flash size 2 MB. The project uses the standard `partitions_two_ota.csv` partition table; no custom `partitions.csv` is present.

Build output goes to `roomba_esp32/build/` (ignored). `idf.py` needs `IDF_PATH` in the environment because `roomba_esp32/CMakeLists.txt` does `include($ENV{IDF_PATH}/tools/cmake/project.cmake)`.

## 3. Firmware: OTA server

The firmware performs an OTA check **before** starting the robot, on every boot:

1. `OtaManager::update_firmware()` connects to Wi-Fi and waits up to 15 s (`WIFI_CONNECT_TIMEOUT_MS`) for an IP; on timeout it logs an error and returns so the robot still boots. Once associated it does `esp_https_ota_begin()` on `secrets::kOtaUrl` (plain HTTP is allowed by the sdkconfig flags above).
2. It reads the server image header with `esp_https_ota_get_img_desc()` and compares `version`, `date` and `time` against the running partition (`esp_ota_get_partition_description`).
3. Identical -> `esp_https_ota_abort()` and continue booting with Wi-Fi still associated.
4. Different -> download via `esp_https_ota_perform()` in a loop until not `ESP_ERR_HTTPS_OTA_IN_PROGRESS`, then `esp_https_ota_finish()` and `esp_restart()` after 1 s.
5. Any connection/header error is logged and the boot continues (no retry).

To publish a build, serve the built binary at the configured path, e.g.:

```bash
cd roomba_esp32/build
python3 -m http.server 7777          # serves roomba.bin at http://<server-ip>:7777/roomba.bin
```

The file must be the flashable app image (`build/roomba.bin`) so that its embedded app descriptor carries version/date/time.

## 4. ROS 2 workspace: build

From `roomba_ws/`:

```bash
source /opt/ros/<distro>/setup.bash     # distro is not pinned in the repo
colcon build --symlink-install
source install/setup.bash
```

Packages: `roomba_interfaces` (rosidl, ament_cmake), `roomba_driver` (active), `roomba_core` (legacy). `roomba_interfaces/CMakeLists.txt` forces Python to `$CONDA_PREFIX/bin/python` when `CONDA_PREFIX` is set, so build inside the same mamba/conda env that provides ROS 2 (the repo's untracked config references `/home/nugas/.local/share/mamba/envs/ros2_env`). `slam_toolbox` and `nav2_bringup` must be installed alongside.

Run the linter tests (stock ament templates, identical in both Python packages):

```bash
colcon test --packages-select roomba_driver roomba_core
colcon test-result --verbose
```

## 5. ROS 2: run

Active bring-up:

```bash
ros2 launch roomba_driver bringup.launch.py
# defaults: use_slam:=true  use_nav2:=true
```

`bringup.launch.py` starts:

- static TF `base_footprint -> base_link`, `base_link -> laser_frame` (x=0.1, z=0.08); `odom -> base_footprint` comes from `odometry_node`
- `roomba_driver/udp_bridge`
- `roomba_driver/hardware_node`
- `roomba_driver/odometry_node`
- `slam_toolbox` `online_async_launch.py` with `roomba_driver/config/slam_toolbox_params.yaml` (if `use_slam`)
- `nav2_bringup` `navigation_launch.py` with `roomba_driver/config/nav2_params.yaml` (if `use_nav2`)

Set the ESP32 address if it differs from the default `192.168.178.71`:

```bash
ros2 launch roomba_driver bringup.launch.py \
  nav2_params_file:=/abs/path/to/nav2_params.yaml
```

`esp_ip` is a parameter of `udp_bridge`; it also self-corrects from the source address of incoming LiDAR/heartbeat packets.

Legacy (do not run at the same time as the above — same service names):

```bash
ros2 launch roomba_core autonomy.launch.py
```

## 6. Verify

```bash
ros2 topic echo /scan --once
ros2 topic echo /roomba/encoders --once
ros2 topic hz /odom
ros2 service call /roomba/safe std_srvs/srv/Trigger
ros2 run tf2_tools view_frames
```
