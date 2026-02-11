#include "alerts.h"
#include "driver/twai.h"
#include "esp_log.h"
#include "esp_err.h"

#define CAN_RX_GPIO GPIO_NUM_15
#define CAN_TX_GPIO GPIO_NUM_16

static const char *TAG = "CAN_ALERT";

void can_alert_monitor_task(void *pvParameters)
{
    uint32_t alerts;

    while (1) {
        if (twai_read_alerts(&alerts, portMAX_DELAY) == ESP_OK) {
            if (alerts & TWAI_ALERT_BUS_OFF) {
                ESP_LOGW(TAG, "CAN Bus-Off detected. Restarting driver.");

                twai_stop();
                twai_driver_uninstall();

                // Reconfigure and restart TWAI driver
                twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, TWAI_MODE_NORMAL);
                twai_timing_config_t t_config = TWAI_TIMING_CONFIG_125KBITS(); 
                twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

                ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
                ESP_ERROR_CHECK(twai_start());

                // Re-enable alerts
                uint32_t alerts_to_enable = TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_OFF;
                ESP_ERROR_CHECK(twai_reconfigure_alerts(alerts_to_enable, NULL));

                ESP_LOGI(TAG, "TWAI driver restarted.");
            }
        }
    }
}
