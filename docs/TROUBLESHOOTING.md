# Troubleshooting

Symptoms are described from the code's actual behaviour. Where a fix is named, it is the minimal change to the source; none of these are applied yet.

## 1. Build fails: `secrets.hpp: No such file or directory`

`roomba_esp32/main/secrets.hpp` is listed in `roomba_esp32/.gitignore` and is not tracked (git history contains only `secrets.example.hpp`). `main.cpp` includes `"secrets.hpp"` directly.

Fix:

```bash
cd roomba_esp32/main && cp secrets.example.hpp secrets.hpp
```

and fill in the four constants. Note `main.cpp` also hardcodes `"192.168.178.62"` for the UDP bridge, so setting only `kServerIp` is not enough for telemetry to reach a different PC.

## 2. Robot never streams anything after power-on (Wi-Fi / OTA boot hang)

`OtaManager::update_firmware()` runs before the Roomba, LiDAR or bridge are touched, and it contains:

```cpp
xEventGroupWaitBits(wifi_event_group, BIT0, pdFALSE, pdFALSE, portMAX_DELAY);
```

There is no timeout and no retry. If the SSID/password are wrong, the AP is absent, or the wrong band/2.4 GHz AP is configured, `app_main` blocks here forever — no Roomba init, no LiDAR task, no UDP, and the monitor only shows "Waiting for IP...".

Check in order:
- Serial monitor at 115200 on UART0 for `OTA: Connecting to Wi-Fi...` then `OTA: Waiting for IP...` with nothing after.
- Confirm `kWifiSsid` / `kWifiPass` in `secrets.hpp` (credentials are plaintext there; the repo does not implement WPA-Enterprise or 5 GHz).
- Confirm the AP is reachable and the ESP32 is within range; there is no visible failure log because the event handler only sets a bit on `IP_EVENT_STA_GOT_IP`.
- Once associated, `print_current_ip()` logs the station IP; if that line appears, Wi-Fi is fine and the next stage is OTA.

OTA-specific hang/shear:
- `esp_https_ota_begin()` failing logs `Failed to connect to update server. Proceeding to boot.` and returns — that is non-fatal, the robot still starts. So a reachable-but-wrong OTA URL still boots; an unreachable Wi-Fi does not.
- If the OTA server serves a file whose app descriptor differs on every build (date/time), the board will download and `esp_restart()` on every power-up. Expect ~1 s of boot delay and an OTA log each time; that is by design (version + date + time compared via `memcmp`).
- `esp_https_ota_perform()` is looped until it returns something other than `ESP_ERR_HTTPS_OTA_IN_PROGRESS`; an interrupted download logs `Download interrupted. Proceeding to boot.` and continues with the old image.

## 3. ESP32 does not boot / boot-loops when the LiDAR is connected

LiDAR RX is **GPIO12 (MTDI)**, a strapping pin that selects the flash voltage at reset. `main.cpp` configures it as UART2 RX with no pull-down, and `Roomba::init()`/`LDS02RR::start()` run after Wi-Fi. If the LiDAR TX line idles high at reset, the chip may misread the strapping value.

Diagnosis and mitigation:
- Disconnect the LiDAR TX line and power-cycle: if the board boots normally, this is the cause.
- Check the LiDAR module's TX idle level at reset with a meter. `[TODO: verify on hardware]`
- Measure with an external pull-down on GPIO12, or move the LiDAR RX to a non-strapping pin (requires editing `main.cpp` and reflashing).
- Look for `rst:0x... (SW_CPU_RESET)` / flash-voltage messages in the ROM boot log at 115200 before the app starts.

## 4. Roomba does not respond to OI commands (BRC wake pulse)

`Roomba::init()` drives BRC (GPIO4) low for 500 ms then high for 200 ms (`Roomba::wake()`), then sends START (128), waits 20 ms, then SAFE (131). There is no acknowledgment check anywhere — the firmware never reads the Roomba's response to verify the wake worked.

If the robot ignores commands:
- Verify the BRC line is wired to GPIO4 and that the Roomba is asleep vs. awake: the pulse is the only wake mechanism; the firmware never checks a button press or `Days`/`Hour` clock.
- Verify the Roomba OI port baud is 115200 (the firmware and `roomba.hpp` default assume 115200 8N1; the OI default baud is not configured at runtime — there is no BAUD (129) command sent).
- Verify BRC is open-drain with pull-up: `io_conf.mode = GPIO_MODE_OUTPUT_OD`, `pull_up_en = GPIO_PULLUP_ENABLE`; an external strong pull-down or an active-high driver on that line will fight it.
- Note the failsafe recovery path sends `wake()` + `start()` + `safeMode()`; if the robot keeps landing in Passive/Safe unexpectedly, check the failsafe log line `FAILSAFE: no server for ... ms — stopping + powering down`.
- Check telemetry: if `UDP 8891` datagrams arrive on the PC but `hardware_node` sees no 6-byte replies, the issue is the Query List or OI mode, not the wake — see #5.

## 5. UDP / IP mismatch: no `/scan`, no `/roomba/*`

Multiple independent IPs must agree; see `CONFIGURATION.md`. Failure modes:

- **Firmware sends to the wrong PC:** `main.cpp` uses the literal `"192.168.178.62"`, not `secrets::kServerIp`. If the PC's IP changed, telemetry, LiDAR and heartbeat all go to the void. Symptom: ESP logs show `Heartbeat sender to UDP 8892 @ 1 Hz` but nothing arrives at the PC.
- **PC sends commands to the wrong ESP:** `udp_bridge` parameter `esp_ip` defaults to `192.168.178.71`. `ros2 param get /udp_bridge esp_ip` to check.
- **Firewall:** the PC must accept inbound UDP 8888 and 8891 and 8892, and be able to send UDP 8889/8890 to the ESP.
- **Subnet mismatch:** both sides are on the same /24 by convention; nothing in code validates it.
- **Self-correction:** `udp_bridge._drain_lidar()` and `_drain_hb()` set `esp_ip` to the source address of received packets, so after the first LiDAR frame or heartbeat the command destination fixes itself — *if* the defaults are wrong but the ESP can still reach the PC's 8888/8892. If both sides are pointing at the wrong peer, nothing bootstraps.
- **Command path:** `hardware_node` calls `/roomba/send_oi` on `udp_bridge`; that sends to 8889. If `hardware_node` starts before `udp_bridge`, it blocks in `wait_for_service()` until the service appears.
- **Failsafe:** if only 8890 heartbeats are missing (>3 s), the ESP stops the Roomba and drops all commands. The ESP logs `FAILSAFE: no server for N ms`. `udp_bridge` sends `0xFF` to 8890 every 200 ms via `send_heartbeat()`.
- **Log loss is expected:** `RemoteMonitor` sends log text to PC:8890, which no node binds. Do not debug via the UDP log stream; use the serial monitor.
- **`cmd_port` ignored:** `bridge::init()` takes `cmd_port` but the listener binds 8889 unconditionally. Changing the argument does nothing.

## 6. Duplicate TF / missing `nav2_params.yaml` in `bringup.launch.py`

Two known launch defects in `roomba_driver/launch/bringup.launch.py`:

**Duplicate `odom -> base_footprint`:** the launch file starts a `static_transform_publisher` named `odom_to_base_footprint` (identity), while `odometry_node` publishes a dynamic `odom -> base_footprint` from encoder odometry. Two authorities on the same transform causes TF warnings ("TF_REPEATED_DATA" / conflicting transform) and makes SLAM see a frozen origin or jitter. Likewise `base_footprint -> base_link` is published both by the launch file (`base_footprint_to_base_link`) and by `udp_bridge.publish_static_base_link()`.

Fix (choose one): remove the static `odom_to_base_footprint` node from `bringup.launch.py` and the static base_footprint->base_link publish from `udp_bridge` (or drop the ones from launch). Keep exactly one publisher per edge.

**Missing Nav2 params file:** `nav2_params_file` defaults to `roomba_driver/config/nav2_params.yaml`, which does not exist in the package; the only Nav2 file there is the untracked `nav2_slam_params.yaml`. Symptom: Nav2 nodes start and crash with "parameter file not found" / `Failed to load parameters`, or `use_nav2:=true` produces no behavior. Workaround: pass the real path or rename the file.

```bash
ros2 launch roomba_driver bringup.launch.py \
  nav2_params_file:=$(ros2 pkg prefix roomba_driver)/share/roomba_driver/config/nav2_slam_params.yaml
# or skip Nav2 for now:
ros2 launch roomba_driver bringup.launch.py use_nav2:=false
```

**`nav2_slam_params.yaml` is untracked** (git status `??`) and contains two hardcoded BT XML paths under `/home/nugas/.local/share/mamba/envs/ros2_env/...`. On any other machine those paths fail; remove the two `default_nav_*_bt_xml` lines to use Nav2's defaults.

## 7. LiDAR scans look rotated / mirrored

`lds02rr.cpp` computes `angle = 360.0f - (start_angle + step * i)` and `udp_bridge.py` then rotates both arrays by 180 indices (`ranges_mm[180:] + ranges_mm[:180]`). If robot-forward does not match scan-forward, these two lines must be changed together. See `PROTOCOL.md`.

## 8. `ros2 launch roomba_core autonomy.launch.py` fails

- It reads the URDF from the absolute path `/home/nugas/roomba_ws/roomba.urdf`; the repo lives at `roomba_ws/roomba.urdf` under this checkout, so the path is stale. Fix by using `get_package_share_directory` or an absolute path to the real file.
- `roomba_core/setup.py` declares `fake_roomba` and `odom_spy` entry points with no source files, so those executables are missing after `colcon build`.
- Do not run `roomba_core` and `roomba_driver` nodes together: both register `/roomba/*` services and publish `/odom` and `/scan`.

## 9. Odometry drifts / scales wrong

- Wheelbase inconsistency: `hardware_node.py` mixes `/cmd_vel` with 233.0 mm, `odometry_node.py` integrates with 0.235 m, `wanderer.py` assumes 235.0 mm. A mismatch here shows as turning drift.
- `odometry_node.py` constants: `WHEEL_DIAMETER_M = 0.072`, `COUNTS_PER_REV = 508.8`; `ENCODER` packets 43/44 are unpacked unsigned and unwrapped as 16-bit. If distance is off by a constant factor, verify against `wanderer.py` output, which prints `m_per_unit`.
- In legacy `roomba_core/roomba_driver.py`, `dist_scale` is declared but never applied — distance is always `d_mm * -1 / 1000`. Changing the ROS parameter has no effect.

## 10. Quick diagnostic checklist

```bash
# Firmware side (serial monitor, 115200 UART0)
idf.py -p /dev/ttyUSB0 monitor
# expect: OTA -> WIFI -> ROOMBA (TX/RX/BRC pins) -> LDS02RR -> BRIDGE (listener ports) -> MAIN "streaming Wi-Fi packets"

# PC side
ss -lunp | grep -E '8888|8891|8892'         # udp_bridge bound
ros2 node list
ros2 service list | grep /roomba
ros2 topic hz /scan
ros2 topic echo /roomba/raw_reply --once
ros2 run tf2_ros tf2_echo odom base_footprint
```
