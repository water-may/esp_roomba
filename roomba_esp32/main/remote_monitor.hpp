#pragma once

#include <esp_log.h>
#include <lwip/sockets.h>
#include <cstdarg>
#include <cstdio>
#include <cstring>

/**
 * @file remote_monitor.hpp
 * @brief Mirrors ESP_LOG output to a UDP socket for remote debugging.
 */

namespace esp::monitor {

/**
 * @brief Replaces the default ESP-IDF log writer with one that also sends each
 *        formatted log line as a UDP datagram to a fixed host/port.
 *
 * The destination is fixed at init() time; datagrams are fire-and-forget
 * (no ACK, no retry) and truncated to a 255-byte payload.
 */
class RemoteMonitor {
private:
    static inline int udp_sock = -1;
    static inline struct sockaddr_in dest_addr = {};
    static inline vprintf_like_t default_vprintf = nullptr;

    /**
     * @brief vprintf hook: forwards to the previous logger, then ships the line over UDP.
     *
     * The argument list is consumed by whichever formatter runs, so a va_copy()
     * is taken up front and each consumer gets its own copy.
     *
     * @param fmt  printf-style format string.
     * @param args Argument list.
     * @return Number of characters written by the original logger.
     */
    static int udp_log_vprintf(const char *fmt, va_list args) {
        /* Both formatters consume their va_list: one copy per consumer. */
        va_list args_copy;
        va_copy(args_copy, args);

        int len = 0;
        if (default_vprintf) {
            len = default_vprintf(fmt, args);
        }

        if (udp_sock >= 0) {
            char log_buffer[256]; // fixed stack buffer: long lines are clipped, never split
            int res = vsnprintf(log_buffer, sizeof(log_buffer), fmt, args_copy);
            if (res > 0) {
                int send_len = (res < sizeof(log_buffer)) ? res : sizeof(log_buffer) - 1;
                sendto(udp_sock, log_buffer, send_len, 0, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
            }
        }
        va_end(args_copy);

        return len;
    }

public:
    /**
     * @brief Creates the UDP socket and installs the log hook.
     *
     * @param target_ip IPv4 address of the log listener (dotted quad).
     * @param port      UDP destination port.
     *
     * Call once, after Wi-Fi has an IP, before other subsystems log.
     */
    static void init(const char* target_ip, uint16_t port) {
        udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        dest_addr.sin_family = AF_INET;
        dest_addr.sin_port = htons(port);
        dest_addr.sin_addr.s_addr = inet_addr(target_ip);

        default_vprintf = esp_log_set_vprintf(udp_log_vprintf);
        
        ESP_LOGI("MONITOR", "Remote logging initialized on %s:%d", target_ip, port);
    }
};

} // namespace esp::monitor