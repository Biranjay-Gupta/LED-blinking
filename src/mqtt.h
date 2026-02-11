#ifndef MQTT_H
#define MQTT_H

#define vehicle_disconnected 1
#define vehicle_connected 2
#define energy_transfer_allowed 3
#define charging_in_progress 4
#define post_charging 5

// Estimation state variables



#include "mqtt_client.h"


void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data);
void mqtt_app_start(void);
void mqtt_publish(const char *topic, const char *message);
void status_publisher_task(void* pvParameters);
char random_alnum(void);
void generate_vehicle_id(char *buffer,
                         size_t buffer_len,
                         int stationId,
                         const char *gunId);

#endif // MQTT_H