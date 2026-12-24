#include "roomba/roomba.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/**
 * @file roomba.cpp
 * @brief Roomba Open Interface command implementation (UART + BRC).
 */

static const char *TAG = "ROOMBA";



namespace esp::roomba {


/** @brief Roomba Open Interface opcodes used by this driver (decimal, per OI spec). */
namespace OpCode {
    constexpr uint8_t START         = 128;
    constexpr uint8_t CONTROL       = 130;
    constexpr uint8_t SAFE          = 131;
    constexpr uint8_t DOCK          = 143;
    constexpr uint8_t CLEAN         = 135;


    constexpr uint8_t FULL          = 132;
    constexpr uint8_t POWER         = 133;
    constexpr uint8_t MOTORS        = 138;
    constexpr uint8_t DRIVE         = 137;
    constexpr uint8_t DRIVE_DIRECT  = 145;
}

Roomba::Roomba(uart_port_t uart_num, gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t brc_pin, int baud_rate)
    : m_uart_num(uart_num), m_tx_pin(tx_pin), m_rx_pin(rx_pin), m_brc_pin(brc_pin), m_baud_rate(baud_rate) {}

esp_err_t Roomba::init() {
    /* BRC is an open-drain output with the internal pull-up enabled: driving 0
     * pulls the line low (button pressed), releasing it lets the pull-up take
     * it high. Idle state is high. */
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT_OD;
    io_conf.pin_bit_mask = (1ULL << m_brc_pin);
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&io_conf);

    gpio_set_level(m_brc_pin, 1);

    uart_config_t uart_config = {};
    uart_config.baud_rate = m_baud_rate;
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity    = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_config.source_clk= UART_SCLK_DEFAULT;


    ESP_ERROR_CHECK(uart_param_config(m_uart_num, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(m_uart_num, m_tx_pin, m_rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    
    /* RX-only ring buffer of 1024 bytes; no TX buffer, no event queue. */
    ESP_ERROR_CHECK(uart_driver_install(m_uart_num, 1024, 0, 0, NULL, 0));

    ESP_LOGI(TAG, "Roomba UART initialized on TX=%d, RX=%d, BRC=%d", m_tx_pin, m_rx_pin, m_brc_pin);

    wake();
    start();
    safeMode();

    return ESP_OK;
}

void Roomba::wake() {
    ESP_LOGI(TAG, "Pulsing BRC pin to wake up Roomba...");
    // Pull BRC LOW for 500ms to simulate a button press / wake trigger
    /* 500 ms low = a human-length button press; shorter pulses can be ignored. */
    gpio_set_level(m_brc_pin, 0);
    vTaskDelay(pdMS_TO_TICKS(500));
    // Let BRC float HIGH via internal pull-up
    gpio_set_level(m_brc_pin, 1);
    // Give Roomba CPU time to boot (200 ms before the first OI command)
    vTaskDelay(pdMS_TO_TICKS(200));
}

void Roomba::sendCommand(const uint8_t* data, size_t len) {
    uart_write_bytes(m_uart_num, (const char*)data, len);
}

void Roomba::start() {
    uint8_t cmd = OpCode::START;
    sendCommand(&cmd, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
}


void Roomba::dock() {
    uint8_t cmd = OpCode::DOCK;
    sendCommand(&cmd, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
}

void Roomba::clean() {
    uint8_t cmd = OpCode::CLEAN;
    sendCommand(&cmd, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
}

void Roomba::safeMode() {
    uint8_t cmd = OpCode::SAFE;
    sendCommand(&cmd, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_LOGI(TAG, "Roomba entered SAFE mode");
}

void Roomba::fullMode() {
    uint8_t cmd = OpCode::FULL;
    sendCommand(&cmd, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_LOGI(TAG, "Roomba entered FULL mode");
}

void Roomba::powerDown() {
    uint8_t cmd = OpCode::POWER;
    sendCommand(&cmd, 1);
}

void Roomba::drive(int16_t velocity, int16_t radius) {
    uint8_t cmd[5] = {
        OpCode::DRIVE,
        static_cast<uint8_t>((velocity >> 8) & 0xFF),
        static_cast<uint8_t>(velocity & 0xFF),
        static_cast<uint8_t>((radius >> 8) & 0xFF),
        static_cast<uint8_t>(radius & 0xFF)
    };
    sendCommand(cmd, sizeof(cmd));
}

void Roomba::driveDirect(int16_t right_velocity, int16_t left_velocity) {
    uint8_t cmd[5] = {
        OpCode::DRIVE_DIRECT,
        static_cast<uint8_t>((right_velocity >> 8) & 0xFF),
        static_cast<uint8_t>(right_velocity & 0xFF),
        static_cast<uint8_t>((left_velocity >> 8) & 0xFF),
        static_cast<uint8_t>(left_velocity & 0xFF)
    };
    sendCommand(cmd, sizeof(cmd));
}

void Roomba::stop() {
    driveDirect(0, 0);
}

void Roomba::setMotors(bool main_brush, bool side_brush, bool vacuum) {
    /* OI Motors bitmask: bit0 side brush, bit1 vacuum, bit2 main brush. */
    uint8_t bits = 0;
    if (side_brush) bits |= (1 << 0);
    if (vacuum)     bits |= (1 << 1);
    if (main_brush) bits |= (1 << 2);

    uint8_t cmd[2] = {OpCode::MOTORS, bits};
    sendCommand(cmd, sizeof(cmd));
}
}