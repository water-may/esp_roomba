#include "lidar/lds02rr.hpp"
#include <esp_log.h>
#include <esp_timer.h>
#include <cstring>
#include <cmath>

/**
 * @file lds02rr.cpp
 * @brief LDS-02RR frame parser and PWM motor control.
 *
 * Frame format (47 bytes): 0x54 0x2C | 2 bytes | start angle (0.01 deg, LE)
 * | 12 x (dist uint16 LE mm, quality uint8) | end angle (0.01 deg, LE) | 3 bytes.
 */

static const char *TAG = "LDS02RR";

namespace esp::lidar {

/* 10 kHz carrier: comfortably above the audible band so the motor drive does
 * not whine, and still fine for the LiDAR's PWM speed input. */
constexpr uint32_t PWM_FREQ = 10000;
/* 11-bit resolution = 2048 steps, so a 0.65 duty maps to ~1331 counts. */
constexpr ledc_timer_bit_t PWM_RES = LEDC_TIMER_11_BIT;

LDS02RR::LDS02RR() : LDS02RR(Config{}) {}

LDS02RR::LDS02RR(const Config& config) : config_(config) {
    std::memset(&buffers_[0], 0, sizeof(LidarScan));
    std::memset(&buffers_[1], 0, sizeof(LidarScan));
}

LDS02RR::~LDS02RR() { stop(); }

void LDS02RR::setScanCallback(ScanCallback callback) {
    callback_ = callback;
}

void LDS02RR::initPwm() {
    /* LEDC low-speed timer 0 / channel 0 drive the motor speed pin. */
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode       = LEDC_LOW_SPEED_MODE;
    timer_cfg.duty_resolution  = PWM_RES;
    timer_cfg.timer_num        = LEDC_TIMER_0;
    timer_cfg.freq_hz          = PWM_FREQ;
    timer_cfg.clk_cfg          = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t chan_cfg = {};
    chan_cfg.gpio_num          = config_.pwm_pin;
    chan_cfg.speed_mode        = LEDC_LOW_SPEED_MODE;
    chan_cfg.channel           = LEDC_CHANNEL_0;
    chan_cfg.timer_sel         = LEDC_TIMER_0;
    chan_cfg.duty              = 0;
    chan_cfg.hpoint            = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&chan_cfg));
}

void LDS02RR::initUart() {
    uart_config_t uart_cfg = {};
    uart_cfg.baud_rate  = config_.baud_rate;
    uart_cfg.data_bits  = UART_DATA_8_BITS;
    uart_cfg.parity     = UART_PARITY_DISABLE;
    uart_cfg.stop_bits  = UART_STOP_BITS_1;
    uart_cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    uart_cfg.source_clk = UART_SCLK_DEFAULT;

    /* Note: driver install happens before param_config (reverse of the usual order). */
    ESP_ERROR_CHECK(uart_driver_install(config_.uart_port, 2048, 0, 20, &uart_queue_, 0));
    ESP_ERROR_CHECK(uart_param_config(config_.uart_port, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(config_.uart_port, config_.tx_pin, config_.rx_pin,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

void LDS02RR::initHardware() {
    initPwm();
    initUart();
}

void LDS02RR::setMotorSpeed(float duty_ratio) {
    if (duty_ratio < 0.0f) duty_ratio = 0.0f;
    if (duty_ratio > 1.0f) duty_ratio = 1.0f;
    uint32_t max_duty = (1 << PWM_RES) - 1;
    uint32_t duty = static_cast<uint32_t>(duty_ratio * max_duty);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

esp_err_t LDS02RR::start() {
    if (is_running_) return ESP_OK;
    initHardware();
    is_running_ = true;
    /* 0.65 duty (from Config) is the tuned value that spins the LDS-02RR at a
     * steady scan rate; it can be changed at runtime via setMotorSpeed(). */
    setMotorSpeed(config_.default_duty);

    /* Parser runs on core 1 at the highest application priority minus one: the
     * UART stream is continuous and must not be starved by the network tasks. */
    BaseType_t ret = xTaskCreatePinnedToCore(
        taskTrampoline, "lds02rr_reader", 4096, this, configMAX_PRIORITIES - 2, &task_handle_, 1
    );
    return (ret == pdPASS) ? ESP_OK : ESP_FAIL;
}

void LDS02RR::stop() {
    if (!is_running_) return;
    is_running_ = false;
    setMotorSpeed(0.0f);
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
        task_handle_ = nullptr;
    }
    uart_driver_delete(config_.uart_port);
}

void LDS02RR::taskTrampoline(void* arg) {
    static_cast<LDS02RR*>(arg)->run();
    vTaskDelete(nullptr);
}

void LDS02RR::run() {
    uint8_t rx_buf[256];
    uart_event_t event;
    ESP_LOGI(TAG, "High-Performance LiDAR parser started.");

    while (is_running_) {
        if (xQueueReceive(uart_queue_, (void*)&event, portMAX_DELAY)) {
            if (event.type == UART_DATA) {
                int len = uart_read_bytes(config_.uart_port, rx_buf, event.size, portMAX_DELAY);
                if (len > 0) {
                    processDataChunk(rx_buf, len);
                }
            } else if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
                ESP_LOGW(TAG, "UART Buffer Overflow.");
                uart_flush_input(config_.uart_port);
                xQueueReset(uart_queue_);
            }
        }
    }
}

void LDS02RR::processDataChunk(const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        uint8_t b = data[i];

        if (frame_index_ == 0) {
            /* Sync byte 1 of 2: 0x54 0x2C marks the start of a 47-byte frame. */
            if (b == 0x54) frame_buf_[frame_index_++] = b;
        } else if (frame_index_ == 1) {
            if (b == 0x2C) frame_buf_[frame_index_++] = b;
            else frame_index_ = (b == 0x54) ? 1 : 0; // re-arm if 0x54 repeats
        } else {
            frame_buf_[frame_index_++] = b;
            if (frame_index_ >= FRAME_SIZE) {
                parseFrame();
                frame_index_ = 0;
            }
        }
    }
}

void LDS02RR::parseFrame() {
    /* Angles are uint16 LE in units of 0.01 degree (max 36000 = 360.00 deg). */
    uint16_t start_angle_raw = frame_buf_[4]  | (frame_buf_[5]  << 8);
    uint16_t end_angle_raw   = frame_buf_[42] | (frame_buf_[43] << 8);

    // Reject only truly impossible angles
    if (start_angle_raw > 36000 || end_angle_raw > 36000) return;

    float start_angle = start_angle_raw / 100.0f;
    float end_angle   = end_angle_raw   / 100.0f;

    // Per-point angular step within this frame: 12 points -> 11 intervals
    float diff = end_angle - start_angle;
    if (diff < 0.0f) diff += 360.0f;
    float step = diff / 11.0f;

    // Populate the active buffer with this frame's 12 points
    LidarScan& current_scan = buffers_[active_buf_idx_];
    for (int i = 0; i < 12; ++i) {
        int offset = 6 + (i * 3);
        uint16_t dist_mm = frame_buf_[offset] | (frame_buf_[offset + 1] << 8);
        uint8_t  quality = frame_buf_[offset + 2];

        float angle = 360.0f - (start_angle + step * i);
        /* Angle inversion: the LDS-02RR reports angles in the opposite rotational
         * sense to the ROS convention used downstream, so they are mirrored here
         * (theta -> 360 - theta). The host partially compensates with a 180-index
         * array rotation in udp_bridge.py::_publish_lidar(); change both together. */
        while (angle >= 360.0f) angle -= 360.0f;
        while (angle <  0.0f)  angle += 360.0f;

        int idx = static_cast<int>(std::round(angle)) % 360;
        if (dist_mm > 0) {
            current_scan.distances[idx] = dist_mm;
            current_scan.qualities[idx] = quality;
        }
    }

    // --- Wrap detection ---
    // Two independent conditions, either fires a dispatch:
    //   1. The frame itself wraps (end < start)
    //   2. We missed the wrap frame — last end was near top, this start is near bottom
    // (270/90 deg thresholds leave a wide margin on either side of the seam.)
    bool wrapped_this_frame = (end_angle < start_angle);
    bool wrapped_since_last = (last_end_angle_ > 270.0f) && (start_angle < 90.0f);

    if (wrapped_this_frame || wrapped_since_last) {
        current_scan.timestamp_us = esp_timer_get_time();
        if (callback_) {
            callback_(current_scan);
        }
        // Ping-pong buffer swap and clear
        active_buf_idx_ = (active_buf_idx_ + 1) % 2;
        std::memset(&buffers_[active_buf_idx_], 0, sizeof(LidarScan));
    }

    last_end_angle_ = end_angle;
}

} // namespace esp::lidar