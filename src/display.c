#include "display.h"
#include <stdint.h>
#include <stdio.h>

StationStatus result = { 
    .gun1_display   = DISPLAY_HOME_PAGE,  // Default value
    .gun1_state     = STATE_DISCONNECTED,    // Default value
    .gun2_display   = DISPLAY_HOME_PAGE,  // Default value
    .gun2_state     = STATE_DISCONNECTED    // Default value
};

int temp = 0;

StationStatus station_state_update(const uint8_t* evConnectionStateType, const uint8_t gun_id ) {

    // State update logic
    // if(*stopCharging_ack == 4)
    // printf("Gun ID: %d, EV Connection State: %d\n", gun_id, *evConnectionStateType);
    if (*evConnectionStateType == 0) {
            result.gun1_state = STATE_DISCONNECTED;
            result.gun1_display = DISPLAY_HOME_PAGE;
        
    } 
    else if (*evConnectionStateType == 1) {
            result.gun1_state = STATE_CONNECTED;
            result.gun1_display = DISPLAY_CHARGING_PAGE;
    } 
    else if (*evConnectionStateType == 2) {
        result.gun1_state = STATE_CHARGE;
        result.gun1_display = DISPLAY_CHARGING_PAGE;
    } 
        else if (*evConnectionStateType == 3) {
            
            result.gun1_state = STATE_POSTCHARGE;
            result.gun1_display = DISPLAY_STOP_CHARGING_PAGE;

    }
    // printf("Display Page: %d, Charge State: %d\n", result.gun1_display, result.gun1_state);
    // vTaskDelay(10 / portTICK_PERIOD_MS);
    return result;
}