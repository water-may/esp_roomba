#pragma once

#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>
#include <esp_wifi.h>
#include <esp_event.h>
#include <nvs_flash.h>
#include <esp_http_client.h>
#include <esp_https_ota.h>
#include <esp_ota_ops.h>
#include <esp_log.h>

/**
 * @file wifi_ota.hpp
 * @brief Wi-Fi station bring-up and boot-time OTA check.
 *
 * OTA runs synchronously from app_main() before any robot hardware is touched
 * and leaves the Wi-Fi station associated so the UDP bridge can use it.
 */

namespace esp::updater {


const char* TAG = "WIFI";

/**
 * @brief Logs the station interface's current IP, netmask and gateway.
 *
 * Reads the WIFI_STA_DEF netif; logs a warning if it is missing or has no
 * address yet. Safe to call before or after association.
 */
void print_current_ip() {
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (netif) {
        esp_netif_ip_info_t ip_info;
        if (esp_netif_get_ip_info(netif, &ip_info) == ESP_OK) {
            ESP_LOGI(TAG, "Current Station IP: " IPSTR, IP2STR(&ip_info.ip));
            ESP_LOGI(TAG, "Subnet Mask:        " IPSTR, IP2STR(&ip_info.netmask));
            ESP_LOGI(TAG, "Gateway:            " IPSTR, IP2STR(&ip_info.gw));
        } else {
            ESP_LOGW(TAG, "Failed to get IP info");
        }
    } else {
        ESP_LOGW(TAG, "Station netif not found");
    }
}

class OtaManager {
public:
    /** How long to wait for the station to get an IP before booting anyway. */
    static constexpr int WIFI_CONNECT_TIMEOUT_MS = 15000;

    /**
     * @brief Initialises NVS + Wi-Fi STA, then checks @p url for a newer image.
     *
     * Compares the image descriptor (version, date, time) served at @p url with
     * the running partition. Identical or unreachable -> returns and the caller
     * continues booting. Different -> downloads, finishes the OTA and restarts.
     *
     * @param ssid Wi-Fi SSID (copied into wifi_config_t, truncated if too long).
     * @param pass Wi-Fi password (copied into wifi_config_t, truncated if too long).
     * @param url  Full URL of the .bin image (plain HTTP allowed by sdkconfig).
     *
     * @note Waits up to WIFI_CONNECT_TIMEOUT_MS for an IP; on timeout it
     *       returns early and boot continues without Wi-Fi or an OTA check.
     */
    static void update_firmware(const char* ssid, const char* pass, const char* url) {
        ESP_LOGI("OTA", "Initializing NVS Storage...");
        esp_err_t ret = nvs_flash_init();
        if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            ESP_ERROR_CHECK(nvs_flash_erase());
            ret = nvs_flash_init();
        }
        ESP_ERROR_CHECK(ret);

        ESP_LOGI("OTA", "Connecting to Wi-Fi...");
        ESP_ERROR_CHECK(esp_netif_init());
        ESP_ERROR_CHECK(esp_event_loop_create_default());
        esp_netif_create_default_wifi_sta();

        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&cfg));

        EventGroupHandle_t wifi_event_group = xEventGroupCreate();
        /* Single event-group bit (BIT0) set when the station receives its IP. */
        esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
            [](void* arg, esp_event_base_t, int32_t, void*) {
                xEventGroupSetBits(static_cast<EventGroupHandle_t>(arg), BIT0);
            }, wifi_event_group, nullptr);

        wifi_config_t wifi_config = {};
        strncpy(reinterpret_cast<char*>(wifi_config.sta.ssid), ssid, sizeof(wifi_config.sta.ssid) - 1);
        strncpy(reinterpret_cast<char*>(wifi_config.sta.password), pass, sizeof(wifi_config.sta.password) - 1);

        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
        ESP_ERROR_CHECK(esp_wifi_start());
        esp_wifi_connect();

        ESP_LOGI("OTA", "Waiting for IP...");
        /* Bounded wait: if the AP is unreachable the robot still boots, just
         * without Wi-Fi (and without an OTA check). */
        EventBits_t bits = xEventGroupWaitBits(wifi_event_group, BIT0, pdFALSE, pdFALSE,
                                               pdMS_TO_TICKS(WIFI_CONNECT_TIMEOUT_MS));
        if ((bits & BIT0) == 0) {
            ESP_LOGE("OTA", "Wi-Fi connect timed out after %d ms. Continuing boot without network.",
                     WIFI_CONNECT_TIMEOUT_MS);
            return;
        }
        ESP_LOGI("OTA", "Connected! Checking for updates at %s", url);

        esp_http_client_config_t http_config = {};
        http_config.url = url;
        http_config.keep_alive_enable = true;

        esp_https_ota_config_t ota_config = {};
        ota_config.http_config = &http_config;

        esp_https_ota_handle_t https_ota_handle = nullptr;
        esp_err_t err = esp_https_ota_begin(&ota_config, &https_ota_handle);
        if (err != ESP_OK) {
            /* Non-fatal: keep the old image and boot normally. */
            ESP_LOGE("OTA", "Failed to connect to update server. Proceeding to boot.");
            return;
        }

        esp_app_desc_t server_app_desc;
        err = esp_https_ota_get_img_desc(https_ota_handle, &server_app_desc);
        if (err != ESP_OK) {
            ESP_LOGE("OTA", "Failed to read firmware header. Proceeding to boot.");
            esp_https_ota_abort(https_ota_handle);
            return;
        }

        esp_app_desc_t running_app_desc;
        esp_ota_get_partition_description(esp_ota_get_running_partition(), &running_app_desc);

        /* Same-build detector: version + build date + build time must all match. */
        bool same_version = memcmp(server_app_desc.version, running_app_desc.version, sizeof(server_app_desc.version)) == 0;
        bool same_date    = memcmp(server_app_desc.date, running_app_desc.date, sizeof(server_app_desc.date)) == 0;
        bool same_time    = memcmp(server_app_desc.time, running_app_desc.time, sizeof(server_app_desc.time)) == 0;

        if (same_version && same_date && same_time) {
            ESP_LOGI("OTA", "Firmware is already up to date! Skipping download and starting robot.");
            esp_https_ota_abort(https_ota_handle);
            return; // Exit OTA cleanly, leaving Wi-Fi connected for the UDP stream!
        }

        ESP_LOGI("OTA", "New firmware detected! Downloading and installing...");
        /* esp_https_ota_perform() returns ESP_ERR_HTTPS_OTA_IN_PROGRESS while streaming. */
        while (1) {
            err = esp_https_ota_perform(https_ota_handle);
            if (err != ESP_ERR_HTTPS_OTA_IN_PROGRESS) {
                break;
            }
        }

        if (esp_https_ota_is_complete_data_received(https_ota_handle) != true) {
            ESP_LOGE("OTA", "Download interrupted. Proceeding to boot.");
            esp_https_ota_abort(https_ota_handle);
        } else {
            err = esp_https_ota_finish(https_ota_handle);
            if (err == ESP_OK) {
                ESP_LOGI("OTA", "OTA Update Successful! Rebooting into new firmware...");
                vTaskDelay(pdMS_TO_TICKS(1000)); // let the log line flush before reset
                esp_restart();
            } else {
                ESP_LOGE("OTA", "OTA Install failed.");
            }
        }
    }
};

} // namespace esp::updater