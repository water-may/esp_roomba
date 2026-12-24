# Hardware

All pin assignments below are taken from `roomba_esp32/main/main.cpp`, which overrides the constructor defaults in `roomba_esp32/components/roomba/include/roomba/roomba.hpp` and `roomba_esp32/components/lidar/include/lidar/lds02rr.hpp`.

## ESP32 pinout (as built)

| Function | GPIO | Peripheral | Source | Notes |
|---|---|---|---|---|
| Roomba OI TX (ESP -> Roomba RXD) | 25 | UART_NUM_1 TX | `main.cpp`, `Roomba(..., GPIO_NUM_25, ...)` | 115200 8N1, no flow control |
| Roomba OI RX (Roomba TXD -> ESP) | 22 | UART_NUM_1 RX | `main.cpp` | board default in header is GPIO26; firmware overrides to 22 |
| Roomba BRC (wake / button press) | 4 | GPIO, open-drain output, internal pull-up | `main.cpp`; configured in `roomba.cpp::init()` | header default is GPIO14 |
| LDS-02RR RX (LiDAR TXD -> ESP) | 12 | UART_NUM_2 RX | `main.cpp` | **strapping pin MTDI — see caveat below** |
| LDS-02RR TX | none (`GPIO_NUM_NC`) | UART_NUM_2 TX disabled | `main.cpp` | LiDAR link is one-way; the ESP only listens |
| LDS-02RR motor PWM | 13 | LEDC low-speed, timer 0, channel 0, 10 kHz, 11-bit | `main.cpp`, `lds02rr.cpp` | duty 0.65 default, 0.0 at stop |
| Console / monitor UART | UART0 | `CONFIG_ESP_CONSOLE_UART_NUM=0` @ 115200 | `sdkconfig` | dev board USB-UART |

Unused by firmware: GPIO26 and GPIO14 (the header defaults superseded above). No LiDAR reset/enable pin is driven; `Config` has no reset field.

### GPIO12 strapping-pin caveat

GPIO12 is `MTDI` on ESP32 and selects the flash/PSU voltage at reset (external pull-up at boot makes the chip expect 1.8 V flash). The firmware configures GPIO12 as UART RX with no pull-down, which leaves it floating at reset. If the LiDAR module holds its TX line high during ESP32 reset, the board may fail to boot or misconfigure flash. `[TODO: verify on hardware]` — check the LiDAR TX idle level at reset and add an external pull-down on GPIO12 if needed.

## Power

`[TODO: verify on hardware]` — no power tree, regulator part numbers, battery tap, or current measurements exist in the repository. Facts from code only:

- The Roomba BRC line is driven as open-drain with the ESP32 internal pull-up enabled (`roomba.cpp::init()`), i.e. the ESP only ever pulls the line low; it does not push 3.3 V into the Roomba.
- The LiDAR motor is driven by PWM on GPIO13, interpreted by the LDS-02RR as its motor speed control input.
- The ESP32 enters `esp_deep_sleep_start()` on the `SHUTDOWN` UDP command, after stopping the LiDAR and sending OI opcode 133 (`Power`) to the Roomba (`server_bridge.cpp`).

## Level shifting

`[TODO: verify on hardware]` — the repository contains no level-shifter, resistor, or wiring documentation. The code assumes 3.3 V logic on both UARTs (ESP32 UART pins are not 5 V tolerant) and treats BRC as an open-drain line with internal pull-up only.

## Roomba Mini-DIN (OI / SCI) wiring

`[TODO: verify on hardware]` — connector pin numbers are not documented anywhere in the repository. What the code requires:

- A serial link from the Roomba's OI port to ESP32 UART1 at **115200 8N1**, no hardware flow control (`uart_config` in `roomba.cpp::init()`): ESP GPIO25 -> Roomba RXD, Roomba TXD -> ESP GPIO22.
- Access to the **BRC** (button/roomba-control) line on ESP32 GPIO4, driven low for 500 ms then released high for 200 ms to wake the robot (`Roomba::wake()`). This simulates a button press.
- Common ground between ESP32 and Roomba (implied by the open-drain BRC arrangement and single-ended UART; not stated in code). `[TODO: verify on hardware]`
- Roomba 806 (per `README.md`) — OI protocol version / whether it accepts the 600-series opcodes used here is not asserted in code. `[TODO: verify on hardware]`

## LiDAR (LDS-02RR) specifics from code

- UART: 115200 8N1, RX ring buffer 2048 bytes, event queue depth 20, no TX pin.
- PWM: `LEDC_LOW_SPEED_MODE`, `LEDC_TIMER_0`, `LEDC_CHANNEL_0`, `PWM_FREQ = 10000`, `LEDC_TIMER_11_BIT`, default duty 0.65 (clamped 0.0–1.0 in `setMotorSpeed`).
- Serial protocol: 47-byte frames, sync bytes `0x54 0x2C`, 12 measurement points per frame, start/end angle in 0.01 degree units. Full format in `PROTOCOL.md`.
- The parser rejects frames with a start or end angle above 36000 (0.01 deg units) and drops zero-distance points.
