#pragma once

#include <functional>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <driver/uart.h>
#include <driver/ledc.h>
#include <driver/gpio.h>

/**
 * @file lds02rr.hpp
 * @brief Driver for the LDS-02RR (LD02/LD19-class) 360-degree scanning LiDAR.
 */

namespace esp::lidar {

/**
 * @brief LDS-02RR LiDAR driver: PWM motor control, UART frame parser, scan callbacks.
 *
 * Publishes one LidarScan per complete 360-degree turn through a std::function
 * callback, using a ping-pong buffer pair so the callback never sees a buffer
 * being written.
 */
class LDS02RR {
public:


    /**
     * @brief One complete 360-degree scan, indexed by whole degree (0..359).
     *
     * Laid out as a plain struct so it can be memcpy'd into a UDP datagram
     * (1088 bytes: 720 + 360 + 8, naturally aligned, no padding).
     */
    // complete 360-degree rotation
    struct LidarScan {
        uint16_t distances[360];  ///< Distance in mm at each degree (0-359); 0 = no reading
        uint8_t qualities[360];   ///< Signal quality at each degree
        uint64_t timestamp_us;    ///< esp_timer timestamp (us) when the scan was dispatched
    };


    /**
     * @brief Callback invoked with a completed scan (full 360-degree snapshot, not single points).
     *
     * Called from the parser task context; keep it short (the bridge just does a sendto).
     */
    // Callback now returns a full 360-degree snapshot, not single points
    using ScanCallback = std::function<void(const LidarScan& scan)>;

    /** @brief Hardware and timing configuration; defaults match the board wiring in main.cpp. */
    struct Config {
        uart_port_t uart_port = UART_NUM_2;   ///< UART peripheral for LiDAR data
        gpio_num_t rx_pin     = GPIO_NUM_4;   ///< ESP32 RX (LiDAR TX); note GPIO12 strapping pin if changed
        gpio_num_t tx_pin     = GPIO_NUM_5;   ///< ESP32 TX; set to GPIO_NUM_NC for the one-way link
        gpio_num_t pwm_pin    = GPIO_NUM_2;   ///< LEDC output driving the motor speed input
        uint32_t baud_rate    = 115200;       ///< Standard 47-byte protocol baud
        float default_duty    = 0.65f;        ///< Motor PWM duty (0.0-1.0) applied by start()
    };

    LDS02RR();
    /** @brief Constructs the driver with an explicit configuration (no hardware touched yet). */
    explicit LDS02RR(const Config& config);
    /** @brief Stops the parser task and releases the UART driver. */
    ~LDS02RR();

    LDS02RR(const LDS02RR&) = delete;
    LDS02RR& operator=(const LDS02RR&) = delete;

    /** @brief Registers the callback invoked once per completed 360-degree scan. */
    void setScanCallback(ScanCallback callback);
    /**
     * @brief Initialises PWM + UART, spins the motor and starts the parser task.
     *
     * Idempotent: returns ESP_OK if already running.
     */
    esp_err_t start();
    /** @brief Stops the motor, deletes the parser task and uninstalls the UART driver. */
    void stop();
    /**
     * @brief Sets the motor PWM duty.
     * @param duty_ratio 0.0-1.0 (clamped); converted to the 11-bit LEDC range.
     */
    void setMotorSpeed(float duty_ratio);

private:
    Config config_;
    ScanCallback callback_ = nullptr;
    TaskHandle_t task_handle_ = nullptr;
    QueueHandle_t uart_queue_ = nullptr;
    bool is_running_ = false;

    // Ping-Pong Buffers for HPC zero-copy reading
    LidarScan buffers_[2];       ///< [0]/[1] alternate per dispatched scan
    uint8_t active_buf_idx_ = 0; ///< Index of the buffer currently being filled
    float last_end_angle_ = 0.0f;///< End angle (deg) of the previous frame, for wrap detection

    // Fast state machine variables
    static constexpr size_t FRAME_SIZE = 47; ///< LDS-02RR frame: 2 sync + 4 header + 36 points + 5 tail
    uint8_t frame_buf_[FRAME_SIZE];
    size_t frame_index_ = 0;

    void initHardware();
    void initPwm();
    void initUart();
    static void taskTrampoline(void* arg);
    void run();
    void processDataChunk(const uint8_t* data, size_t len);
    void parseFrame();
};

} // namespace esp::lidar