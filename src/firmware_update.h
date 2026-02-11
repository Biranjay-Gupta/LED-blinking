#ifndef FIRMWARE_UPDATE_H
#define FIRMWARE_UPDATE_H


// void firmware_update_task(void *pvParameters);
void send_block_via_can(int idx);
void firmware_update();

#endif // FIRMWARE_UPDATE_H
