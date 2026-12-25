# Protocol

Everything here is read from `roomba_esp32/main/server_bridge.cpp`, `roomba_esp32/components/lidar/src/lds02rr.cpp`, `roomba_esp32/components/roomba/src/roomba.cpp`, `roomba_ws/src/roomba_driver/roomba_driver/hardware_node.py` and `roomba_ws/src/roomba_driver/roomba_driver/udp_bridge.py`.

## UDP port map

| Port | Owner (listener) | Direction | Payload |
|---|---|---|---|
| 8888 | `udp_bridge` | ESP32 -> PC | `LidarScan` struct, 1088 bytes per full 360° scan (`struct.unpack('<360H360BQ')` on the PC) |
| 8889 | ESP32 `cmd_listener` | PC -> ESP32 | Raw Roomba OI bytes, **or** ASCII `REBOOT` (6 bytes) / `SHUTDOWN` (8 bytes), matched by length + `memcmp` |
| 8890 | ESP32 `hb_listener` | PC -> ESP32 | Heartbeat; payload is ignored entirely. PC `udp_bridge` sends `0xFF` every 200 ms. Also the destination of the ESP32 `RemoteMonitor` log stream (see note) |
| 8891 | `udp_bridge` | ESP32 -> PC | Raw Roomba UART1 bytes, up to 256 bytes per datagram, whatever arrived within a 20 ms read window |
| 8892 | `udp_bridge` | ESP32 -> PC | 1-byte `0xFE` heartbeat at 1 Hz from `hb_sender` |

Notes:
- The firmware's `bridge::init()` binds the command listener to the `cmd_port` argument (main.cpp passes 8889); 8888 and 8891 also come from the arguments. Ports 8890 (heartbeat/log sink) and 8892 (ESP heartbeat) are literal constants.
- `RemoteMonitor` sends every `ESP_LOG` line to `server_ip:8890`. On the PC, port 8890 is only used as the *destination* of outgoing heartbeats and is never bound, so those log datagrams are not received by any node as written.
- `udp_bridge` auto-updates `esp_ip` from the source address of any packet arriving on 8888 or 8892.
- Any packet on 8889 or 8890 refreshes the ESP32 failsafe timer (`note_server_alive()`); timeout is 3000 ms.

### LidarScan wire format (1088 bytes, little-endian)

| Offset | Size | Field |
|---|---|---|
| 0 | 720 | `uint16 distances[360]` — mm per degree index 0..359 |
| 720 | 360 | `uint8 qualities[360]` — signal quality per degree |
| 1080 | 8 | `uint64 timestamp_us` — `esp_timer_get_time()` at dispatch |

C struct is naturally aligned (720 + 360 = 1080, already 8-byte aligned), so size is 1088 with no padding — matches the Python `<360H360BQ`.

## Roomba OI / SCI commands

### Opcodes defined in firmware (`roomba.cpp`, namespace `OpCode`)

| Opcode | Name | Used by |
|---|---|---|
| 128 | START | `Roomba::start()` (also in `init()`), `failsafe_task` recovery |
| 130 | CONTROL | defined, unused |
| 131 | SAFE | `Roomba::safeMode()` — called at `init()` and on failsafe recovery |
| 132 | FULL | `Roomba::fullMode()` — defined, not called from `main.cpp` path |
| 133 | POWER | `Roomba::powerDown()` — on `SHUTDOWN` |
| 135 | CLEAN | `Roomba::clean()` — defined, unused |
| 137 | DRIVE | `Roomba::drive(vel, radius)` (5-byte packet) |
| 138 | MOTORS | `Roomba::setMotors(main, side, vac)` |
| 143 | DOCK | `Roomba::dock()` — defined, unused |
| 145 | DRIVE_DIRECT | `Roomba::driveDirect(right, left)`, `Roomba::stop()` = `driveDirect(0,0)` |

Payload layouts (big-endian, two's complement):
- DRIVE: `[137][vel_hi][vel_lo][rad_hi][rad_lo]`, velocity -500..500 mm/s, radius -2000..2000 mm (header comment: 0x8000 = straight). Firmware header comment says `32768/0x8000 for straight`; `hardware_node._drive` clamps radius to -32768..32767.
- DRIVE_DIRECT: `[145][right_hi][right_lo][left_hi][left_lo]`, -500..500 mm/s per wheel.
- MOTORS: `[138][bits]` with bit0 = side brush, bit1 = vacuum, bit2 = main brush (identical mapping in `roomba.cpp`, `hardware_node.py`, `roomba_driver.py`).

### Opcodes in Python (`hardware_node.py`, identical table in legacy `roomba_driver.py`)

7 RESET, 128 START, 129 BAUD (declared), 130 CONTROL (declared), 131 SAFE, 132 FULL, 133 POWER, 134 SPOT, 135 CLEAN, 136 MAX, 137 DRIVE, 138 MOTORS, 139 LEDS, 140 SONG, 141 PLAY, 142 SENSORS (declared), 143 DOCK, 144 PWM MOTORS (declared), 145 DRIVE_DIRECT, 146 DRIVE_PWM (declared), 148 STREAM (declared), 149 QUERY, 168 SET_TIME, 173 STOP.

Extra packets built by `hardware_node.py`:
- LEDs: `[139][led_bits][power_color][power_intensity]`
- Song: `[140][song_number][n][freq0][dur0]...` with `n <= 16`, `notes` length even. Legacy `roomba_driver.py` additionally validates freq 31..127 and dur 1..255; `hardware_node.py` does not.
- Play: `[141][last_song_number]`; `hardware_node.py` remembers the last programmed song id.
- Set Day/Time: `[168][day][hour][minute]`
- Query List: `[149][count][packet_id...]`

### Query List (149) and reply format

`hardware_node.py` (active):

```
TX: [149, 4, 7, 43, 44, 35]         -> 1 + 2 + 2 + 1 = 6-byte reply
RX: >BHHB  bump_byte, enc_left, enc_right, oi_mode
```

| Packet | Size | Name | Decode |
|---|---|---|---|
| 7 | 1 | bumps/wheel drops | bit0 bump_right, bit1 bump_left, bit2 wheel_drop_right, bit3 wheel_drop_left |
| 43 | 2 | left encoder counts | unpacked unsigned `>H`, wrapped as 16-bit in `odometry_node.py` (`dl > 32767 ? dl-65536`) |
| 44 | 2 | right encoder counts | same |
| 35 | 1 | OI mode | 0 Off, 1 Passive, 2 Safe, 3 Full (comment in legacy driver) |

Legacy `roomba_core/roomba_driver.py` instead queries `[149, 4, 7, 19, 20, 35]` and unpacks `>BhhB`: bumps, distance (mm, signed), angle (deg, signed), OI mode. Its odometry applies `d_m = d_mm * -1 / 1000` and `d_theta = radians(d_deg) * angle_scale`.

Query cadence 5 Hz (`0.2 s` timer) in both nodes; only one query is outstanding at a time (a new one is sent only when the RX buffer is empty), with a 0.4 s stale-buffer flush. Reply bytes arrive via UDP 8891 -> `/roomba/raw_reply` -> byte buffer, reassembled in 6-byte chunks.

## LDS-02RR serial frame format

47 bytes, parsed in `lds02rr.cpp` (`FRAME_SIZE = 47`, `processDataChunk` / `parseFrame`).

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | sync `0x54` |
| 1 | 1 | sync `0x2C` |
| 2..3 | 2 | not read by parser (frame metadata) |
| 4..5 | 2 | start angle, uint16 LE, units of 0.01° |
| 6..41 | 36 | 12 points × 3 bytes: distance uint16 LE (mm), quality uint8 |
| 42..43 | 2 | end angle, uint16 LE, units of 0.01° |
| 44..46 | 3 | not read by parser (timestamp/checksum) |

Parser behaviour:
- Byte-wise state machine: expects `0x54` then `0x2C`; on `0x54` followed by non-`0x2C`, re-tests the byte as a new sync.
- Rejects frames with start or end angle > 36000 (i.e. > 360.00°).
- `step = (end - start, wrapped mod 360) / 11.0` — assumes exactly 12 points per frame; the per-point angle field (offset +2 of each point, not read) is ignored.
- For each point: `angle = 360.0 - (start + step * i)`, normalised to [0,360), `idx = round(angle) % 360`; if `dist_mm > 0`, writes `distances[idx]` and `qualities[idx]`. Zero-distance points are dropped, leaving whatever was in the buffer.
- Dispatch on wrap: either `end_angle < start_angle` or (`last_end_angle_ > 270.0` and `start_angle < 90.0`). On dispatch it stamps `timestamp_us`, calls the callback with the current ping-pong buffer, swaps, and memsets the new active buffer. `last_end_angle_ = end_angle` is updated on every frame.

## Angle inversion (current behaviour, undocumented in code)

Two rotations are applied and neither is commented:

1. `lds02rr.cpp`: `angle = 360.0f - (start_angle + step * i)` — mirrors the scan direction, effectively `theta -> 360 - theta`.
2. `udp_bridge.py::_publish_lidar`: after unpacking, it rotates both arrays by 180 indices:

```python
ranges_mm = ranges_mm[180:] + ranges_mm[:180]
quality   = quality[180:]   + quality[:180]
```

Net effect: a point at raw LiDAR angle θ ends up at `(180 - θ) mod 360` in `/scan`. The LaserScan is stamped `angle_min = 0`, `angle_max = 2π`, `angle_increment = 2π/360`, `range_min = 0.15`, `range_max = 8.0`, `frame_id` from the `scan_frame` parameter (default `laser_frame`), ranges converted mm -> m and `0` kept as `0.0`.

If the robot's forward axis appears rotated in SLAM/Nav2, these two lines are the first place to check — changing one requires changing the other.
