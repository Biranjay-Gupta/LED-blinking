#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdint.h>

typedef enum {
    DISPLAY_HOME_PAGE = 1,
    DISPLAY_CHARGING_PAGE = 2,
    DISPLAY_STOP_CHARGING_PAGE = 3
} display_page_t;

typedef enum {
    STATE_DISCONNECTED = 1,
    STATE_CONNECTED = 2,
    STATE_ETA = 3,
    STATE_CHARGE = 4,
    STATE_POSTCHARGE = 5
} charge_state_t;

typedef struct {
    display_page_t gun1_display;
    charge_state_t gun1_state;
    display_page_t gun2_display;
    charge_state_t gun2_state;
} StationStatus;

// Function declaration (no semicolon if definition follows)
StationStatus station_state_update(const uint8_t* evConnectionStateType, const uint8_t gun_id);

#endif // DISPLAY_H