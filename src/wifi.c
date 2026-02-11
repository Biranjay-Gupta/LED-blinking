#include "wifi.h"
#include "esp_log.h"
#include "driver/gpio.h"
#define TAG "WIFI"
#include "globals.h"
#include <string.h>

typedef enum {
    WIFI_CRED_FLASH,
    WIFI_CRED_DEFAULT
} wifi_cred_mode_t;

wifi_cred_mode_t current_mode = WIFI_CRED_DEFAULT;

static int retry_count = 0;
static int flash_retry_count = 0;
static int default_retry_count = 0;
const int max_retries = 8;
const int max_flash_retries = max_retries;
const int max_default_retries = max_retries;

void wifi_event_handler(void* arg, esp_event_base_t event_base,
    int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        flash_retry_count = 0;
        default_retry_count = 0;
        retry_count = 0;
        esp_wifi_connect();
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t* disconnect_event = (wifi_event_sta_disconnected_t*) event_data;
        ESP_LOGE(TAG, "Disconnect reason: %d", disconnect_event->reason);
        
        retry_count++;
        
        if (current_mode == WIFI_CRED_FLASH) {
            flash_retry_count++;
        } else {
            default_retry_count++;
        }

        ESP_LOGI(TAG, "Retry counts - Total: %d, Flash: %d, Default: %d", 
                retry_count, flash_retry_count, default_retry_count);

        // Check if we should retry with current credentials
        if ((current_mode == WIFI_CRED_FLASH && flash_retry_count <= max_flash_retries) ||
            (current_mode == WIFI_CRED_DEFAULT && default_retry_count <= max_default_retries)) {
            
            ESP_LOGI(TAG, "Retrying with %s credentials (SSID=[%s], pass=[%s])",
                    current_mode == WIFI_CRED_FLASH ? "FLASH" : "DEFAULT",
                    wifi_name, wifi_pass);
            esp_wifi_connect();
            
        } else {
            // Switch to other credentials after max retries
            ESP_LOGE(TAG, "Failed to connect with %s credentials after %d attempts",
                    current_mode == WIFI_CRED_FLASH ? "FLASH" : "DEFAULT",
                    current_mode == WIFI_CRED_FLASH ? flash_retry_count : default_retry_count);

            // Switch mode
            current_mode = (current_mode == WIFI_CRED_FLASH) ? WIFI_CRED_DEFAULT : WIFI_CRED_FLASH;

            ESP_LOGE(TAG, "Switching to %s credentials",
                    current_mode == WIFI_CRED_FLASH ? "FLASH" : "DEFAULT");

            // Load credentials depending on mode
            if (current_mode == WIFI_CRED_FLASH) {
                load_config_from_flash();   
            } else {
                strcpy(wifi_name, DEFAULT_WIFI_SSID);
                strcpy(wifi_pass, DEFAULT_WIFI_PASS);
            }

            // Reset retry counts for the new mode
            retry_count = 0;
            if (current_mode == WIFI_CRED_FLASH) {
                flash_retry_count = 0;
            } else {
                default_retry_count = 0;
            }

            // Apply new config
            wifi_config_t wifi_config = {0};
            strncpy((char *)wifi_config.sta.ssid, wifi_name, sizeof(wifi_config.sta.ssid));
            strncpy((char *)wifi_config.sta.password, wifi_pass, sizeof(wifi_config.sta.password));
            wifi_config.sta.ssid[sizeof(wifi_config.sta.ssid) - 1] = '\0';
            wifi_config.sta.password[sizeof(wifi_config.sta.password) - 1] = '\0';
            wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

            ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
            esp_wifi_connect();
        }
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        // Reset all retry counts on successful connection
        retry_count = 0;
        flash_retry_count = 0;
        default_retry_count = 0;
        
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
    }
}

void wifi_init_sta(void) {
    gpio_set_level(GPIO_NUM_6, 1);  // Signal start of WiFi init

    load_config_from_flash();
    // Initialize network stack
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    // WiFi driver initialization
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    // Register event handlers
    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                  ESP_EVENT_ANY_ID,
                                  &wifi_event_handler,
                                  NULL,
                                  &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                  IP_EVENT_STA_GOT_IP,
                                  &wifi_event_handler,
                                  NULL,
                                  &instance_got_ip));

    // Configure WiFi with global credentials
    wifi_config_t wifi_config = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = {
                .capable = true,
                .required = false
            }
        },
    };
    
    // Safely copy credentials (with null-termination)
    strncpy((char *)wifi_config.sta.ssid, wifi_name, sizeof(wifi_config.sta.ssid));
    strncpy((char *)wifi_config.sta.password, wifi_pass, sizeof(wifi_config.sta.password));
    wifi_config.sta.ssid[sizeof(wifi_config.sta.ssid) - 1] = '\0';
    wifi_config.sta.password[sizeof(wifi_config.sta.password) - 1] = '\0';

    // Start WiFi
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(ESP_IF_WIFI_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    
    gpio_set_level(GPIO_NUM_6, 0);  // Signal end of WiFi init
}