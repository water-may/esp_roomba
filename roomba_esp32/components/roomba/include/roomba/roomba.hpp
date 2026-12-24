#pragma once

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include <cstdint>

/**
 * @file roomba.hpp
 * @brief Minimal iRobot Roomba Open Interface (OI) driver over UART + BRC.
 */

namespace esp::roomba {
/**
 * @brief Open Interface driver for a Roomba: UART command channel plus BRC wake line.
 *
 * Sends raw OI opcodes (see roomba.cpp) and contains no response parsing: reads
 * are handled by the caller (the bridge forwards raw UART bytes to the host).
 * Lifecycle commands (start, clean, safe, ...) pad with a 20 ms vTaskDelay;
 * drive and motor commands are written to the UART immediately.
 */
class Roomba {
public:
    /**
     * @brief Constructs the driver without touching hardware.
     *
     * @param uart_num  ESP-IDF UART peripheral used for OI (default UART_NUM_1).
     * @param tx_pin    ESP32 TX pin wired to the Roomba RXD (default GPIO25).
     * @param rx_pin    ESP32 RX pin wired to the Roomba TXD (default GPIO26).
     * @param brc_pin   BRC (button/roomba-control) line, open-drain (default GPIO14).
     * @param baud_rate OI baud rate (default 115200).
     */
    Roomba(uart_port_t uart_num = UART_NUM_1,
           gpio_num_t tx_pin = GPIO_NUM_25,
           gpio_num_t rx_pin = GPIO_NUM_26,
           gpio_num_t brc_pin = GPIO_NUM_14,
           int baud_rate = 115200);

    /** @brief Configures BRC + UART, then wakes the Roomba and enters Safe mode. */
    esp_err_t init();
    /** @brief Pulls BRC low to simulate a button press and wake the Roomba. */
    void wake();

    /** @brief Sends OI Start (128). */
    void start();
    /** @brief Sends OI Dock (143). */
    void dock();
    /** @brief Sends OI Clean (135). */
    void clean();

    /** @brief Sends OI Safe (131): stops on cliff/wheel-drop. */
    void safeMode();
    /** @brief Sends OI Full (132): no safety stops. */
    void fullMode();
    /** @brief Sends OI Power (133) to put the Roomba to sleep. */
    void powerDown();

    // Drive commands
    // velocity: mm/s (-500 to 500)
    // radius: mm (-2000 to 2000, 32768/0x8000 for straight)
    /** @brief Sends OI Drive (137): velocity mm/s, turn radius mm. */
    void drive(int16_t velocity, int16_t radius);
    /** @brief Sends OI Drive Direct (145): independent right/left wheel speeds in mm/s. */
    void driveDirect(int16_t right_velocity, int16_t left_velocity);
    /** @brief Stops both wheels (Drive Direct 0, 0). */
    void stop();

    /**
     * @brief Sends OI Motors (138) to toggle brushes/vacuum.
     *
     * bit0 = side brush, bit1 = vacuum, bit2 = main brush.
     */
    void setMotors(bool main_brush, bool side_brush, bool vacuum);

private:
    uart_port_t m_uart_num;
    gpio_num_t m_tx_pin;   ///< ESP32 TX -> Roomba RXD
    gpio_num_t m_rx_pin;   ///< Roomba TXD -> ESP32 RX
    gpio_num_t m_brc_pin;  ///< BRC line, driven open-drain low to wake the Roomba
    int m_baud_rate;

    /** @brief Writes one raw command packet to the OI UART. */
    void sendCommand(const uint8_t* data, size_t len);
};
} // namespace esp::roomba