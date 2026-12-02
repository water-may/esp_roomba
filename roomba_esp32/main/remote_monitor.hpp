#pragma once

#include <esp_log.h>
#include <lwip/sockets.h>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace esp::monitor {

class RemoteMonitor {
private:
    // C++17 inline statics allow us to keep this entirely in the header
    static inline int udp_sock = -1;
    static inline struct sockaddr_in dest_addr = {};
    static inline vprintf_like_t default_vprintf = nullptr;

    // The intercepted logging function
    static int udp_log_vprintf(const char *fmt, va_list args) {
        int len = 0;
        // 1. Print to the normal USB serial port first
        if (default_vprintf) {
            len = default_vprintf(fmt, args);
        }

        // 2. Send a copy via UDP Wi-Fi
        if (udp_sock >= 0) {
            char log_buffer[256];
            int res = vsnprintf(log_buffer, sizeof(log_buffer), fmt, args);
            if (res > 0) {
                // Ensure we don't overflow if the log is longer than 256 bytes
                int send_len = (res < sizeof(log_buffer)) ? res : sizeof(log_buffer) - 1;
                sendto(udp_sock, log_buffer, send_len, 0, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
            }
        }
        return len;
    }

public:
    // Initialize the socket and hijack the logger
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