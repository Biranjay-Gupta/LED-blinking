#include "gpio.h"



void gpio_init(void){
    gpio_set_direction(CAN_TASK_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_direction(MQTT_TASK_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_direction(WIFI_TASK_GPIO, GPIO_MODE_OUTPUT);
}
