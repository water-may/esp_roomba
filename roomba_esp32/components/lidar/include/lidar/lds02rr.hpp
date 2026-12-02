#pragma once

#include <functional>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <driver/uart.h>
#include <driver/ledc.h>
#include <driver/gpio.h>

namespace esp::lidar {

class LDS02RR {
public:


    // complete 360-degree rotation
    struct LidarScan {
        uint16_t distances[360];  // Distance in mm at each degree (0-359)
        uint8_t qualities[360];   // Signal quality at each degree
        uint64_t timestamp_us;    // ESP32 system timer timestamp of the scan
    };


    // Callback now returns a full 360-degree snapshot, not single points
    using ScanCallback = std::function<void(const LidarScan& scan)>;

    struct Config {
        uart_port_t uart_port = UART_NUM_2;
        gpio_num_t rx_pin     = GPIO_NUM_4;
        gpio_num_t tx_pin     = GPIO_NUM_5;
        gpio_num_t pwm_pin    = GPIO_NUM_2;
        uint32_t baud_rate    = 115200; // Standard 47-byte protocol baud
        float default_duty    = 0.65f; 
    };

    LDS02RR();
    explicit LDS02RR(const Config& config);
    ~LDS02RR();

    LDS02RR(const LDS02RR&) = delete;
    LDS02RR& operator=(const LDS02RR&) = delete;

    void setScanCallback(ScanCallback callback);
    esp_err_t start();
    void stop();
    void setMotorSpeed(float duty_ratio);

private:
    Config config_;
    ScanCallback callback_ = nullptr;
    TaskHandle_t task_handle_ = nullptr;
    QueueHandle_t uart_queue_ = nullptr;
    bool is_running_ = false;

    // Ping-Pong Buffers for HPC zero-copy reading
    LidarScan buffers_[2];
    uint8_t active_buf_idx_ = 0;
    float last_end_angle_ = 0.0f;

    // Fast state machine variables
    static constexpr size_t FRAME_SIZE = 47;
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