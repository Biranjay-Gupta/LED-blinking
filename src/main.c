#include "mqtt.h"
#include "globals.h"
#include "can.h" 
#include "cJSON.h"
#include "wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include <stdio.h>
#include <stdlib.h>
#include "esp_err.h"
#include <inttypes.h>  
#include "esp_system.h"
#include "alerts.h"
#include "rfid_task.h"
#include "ws2812b.h"


/* Constants */
#define TAG "CHARGING_STATION"
#define STATION_ID stationID
#define HEARTBEAT_INTERVAL_MS 1000
#define QUEUE_LENGTH 2


void app_main(void) {
    //ESP_LOGI(TAG, "Starting Charging Station Application...");
    gpio_set_direction(GPIO_NUM_3, GPIO_MODE_OUTPUT);
    gpio_set_direction(GPIO_NUM_5, GPIO_MODE_OUTPUT);
    gpio_set_direction(GPIO_NUM_6, GPIO_MODE_OUTPUT);



    gpio_set_level(GPIO_NUM_5, 0);
    gpio_set_level(GPIO_NUM_3, 0);
    gpio_set_level(GPIO_NUM_6, 0);

    
    uint8_t mac[6] = {0};  // 6-byte array for a MAC address
    esp_err_t err = esp_wifi_get_mac(ESP_IF_WIFI_STA, mac);
    if (err == ESP_OK) {
        printf("WiFi STA MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
               mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        printf("Error reading MAC address: %d\n", err);
    }

    // NVS initialization
    
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    load_config_from_flash();
    
  

    // Initialize components
    wifi_init_sta();
    mqtt_app_start();
    can_app_start();
    rfid_app_start();
        // ws2812b_start_task();
    ws2812b_init();
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Clear LEDs to ensure clean state
    ws2812b_clear();
    vTaskDelay(pdMS_TO_TICKS(200));
    
    // Set all LEDs to desired color
    ws2812b_set_all(255, 0, 0);
    ws2812b_refresh();

    // Create tasks
    xTaskCreate(status_publisher_task, "mqtt_status", 8192, NULL, 4, NULL);
    xTaskCreate(can_receive_task, "can_receive", 8192, NULL, 5, NULL);
    xTaskCreatePinnedToCore(can_alert_monitor_task, "CAN_AlertMonitor", 4096, NULL, 10, NULL, tskNO_AFFINITY);
    
    // xTaskCreate(can_message_processor_task, "can_process", 8192, NULL, 5, NULL);

    
}

void load_config_from_flash() {
    nvs_handle_t handle;
    if (nvs_open("storage", NVS_READONLY, &handle) == ESP_OK) {
        nvs_get_i32(handle, "group_id", &group_id);
        nvs_get_i32(handle, "station_id", &station_id);
        nvs_get_i32(handle, "location_id", &location_id);
        // nvs_get_i32(handle, "power", &station_power_kw);
        // Load WiFi credentials (new addition)
        size_t required_size = sizeof(wifi_name);
        if (nvs_get_str(handle, "wifi_name", wifi_name, &required_size) != ESP_OK) {
            strcpy(wifi_name, DEFAULT_WIFI_SSID);  // Fallback to default
        }

        required_size = sizeof(wifi_pass);
        if (nvs_get_str(handle, "wifi_pass", wifi_pass, &required_size) != ESP_OK) {
            strcpy(wifi_pass, DEFAULT_WIFI_PASS);  // Fallback to default
        }
        nvs_close(handle);
    }else {
        // If NVS open fails, use defaults
        strcpy(wifi_name, DEFAULT_WIFI_SSID);
        strcpy(wifi_pass, DEFAULT_WIFI_PASS);
    }
}
