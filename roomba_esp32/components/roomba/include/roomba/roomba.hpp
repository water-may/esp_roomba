#pragma once

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include <cstdint>


namespace esp::roomba {
class Roomba {
public:
    Roomba(uart_port_t uart_num = UART_NUM_1,
           gpio_num_t tx_pin = GPIO_NUM_25,
           gpio_num_t rx_pin = GPIO_NUM_26,
           gpio_num_t brc_pin = GPIO_NUM_14,
           int baud_rate = 115200);

    // Hardware init & Open Interface startup
    esp_err_t init();
    void wake();

    // Mode controls
    void start();
    void dock();
    void clean();

    void safeMode();
    void fullMode();
    void powerDown();

    // Drive commands
    // velocity: mm/s (-500 to 500)
    // radius: mm (-2000 to 2000, 32768/0x8000 for straight)
    void drive(int16_t velocity, int16_t radius);
    void driveDirect(int16_t right_velocity, int16_t left_velocity);
    void stop();

    // Cleaning brush motor control
    void setMotors(bool main_brush, bool side_brush, bool vacuum);

private:
    uart_port_t m_uart_num;
    gpio_num_t m_tx_pin;
    gpio_num_t m_rx_pin;
    gpio_num_t m_brc_pin;
    int m_baud_rate;

    void sendCommand(const uint8_t* data, size_t len);
};
} // namespace esp::roomba