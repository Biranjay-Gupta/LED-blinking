#include "rfid_task.h"
#include "rfid-spi.h"
#include "globals.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>
#include <time.h>

static const char *TAG = "RFID_TASK";

/* Helper: safely read boolean config */
static bool cfg_bool(bool (*getter)(bool *)) {
    bool v = false;
    if (getter) {
        getter(&v);
    }
    return v;
}


// Task to poll RFID reader
static void rfid_task(void *pvParameters) {
    ESP_LOGI(TAG, "Initializing RFID...");
    SPI_init();
    pcd_initialization();
    ESP_LOGI(TAG, "RFID Initialized. Starting polling loop...");

    while (1) {
        // printf("Trying to detect something \n");
        if (picc_is_new_card_present() && picc_read_card_serial()) {

                /* Build UID string */
                char uid_str[32] = {0};
                for (int i = 0; i < uid.size; i++) {
                    char byte_str[4];
                    snprintf(byte_str, sizeof(byte_str), "%02X", uid.uidByte[i]);
                    strcat(uid_str, byte_str);
                }

                ESP_LOGI(TAG, "Card Detected! UID(hex): %s", uid_str);

                /* Convert UID to padded decimal string */
            

                strncpy(current_id_tag, uid_str, sizeof(current_id_tag) - 1);
                current_id_tag[sizeof(current_id_tag) - 1] = '\0';
                // store this id_tag in global variable and use it for mqtt publish
                ESP_LOGI(TAG, "Current ID Tag set to: %s", current_id_tag);
                atomic_store(&isRfidTapped, true);
            
            }

            /* Halt card */
            picc_halt_a();
            pcd_stop_cryptol();

            vTaskDelay(pdMS_TO_TICKS(2000));
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }


void rfid_app_start(void) {
    xTaskCreate(rfid_task, "rfid_task", 8192, NULL, 5, NULL);
}
