#ifndef CAN_FIRMWARE_SYNC_H
#define CAN_FIRMWARE_SYNC_H

#include "freertos/event_groups.h"

// Event group handle shared by CAN and Firmware code
extern EventGroupHandle_t can_event_group;

// Event bit to signal expected CAN response arrived
#define CAN_RESP_RECEIVED_BIT (1 << 0)

// Variables to store expected response info (declare as extern here)
extern uint32_t expected_resp_id;
extern uint8_t expected_resp_data[8];
extern size_t expected_resp_data_len;
extern bool wait_for_response;

#endif
