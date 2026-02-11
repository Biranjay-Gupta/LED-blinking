#ifndef GLOBALS_H
#define GLOBALS_H
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "can.h"
#include <stdatomic.h>
#include "nvs_flash.h"
#define MAX_FW_BLOCKS 2048
#define MAX_BLOCK_SIZE 512
#define MAX_BLOCKS 16
#define MAX_FW_SIZE (200 * 1024)  // 131072 bytes
// #include "freertos/atomic.h"
#define NUM_GUNS 1
// // #define stationID station_id
#define DEFAULT_WIFI_SSID "AirFiber-tbegur"
#define DEFAULT_WIFI_PASS "9014396321"

 TaskHandle_t led_task_handle = NULL;
 QueueHandle_t led_queue = NULL;


typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} led_color_t;

// #define DEFAULT_WIFI_SSID "Bhargarwa"
// #define DEFAULT_WIFI_PASS "147258369"

// #define DEFAULT_WIFI_SSID "Sooper_Charger_01"
// #define DEFAULT_WIFI_PASS "87654321"

extern char current_id_tag[32];

extern int32_t group_id;
extern int32_t station_id;
extern int32_t location_id;
extern int32_t station_power_kw_left;
extern int32_t station_power_kw_right;
extern int32_t STATION_ID;
// #define version 00.00.00

extern SemaphoreHandle_t gun_mutexes[NUM_GUNS];
extern QueueHandle_t gun_queues[NUM_GUNS];

extern CAN_Message canMessages[];
extern const size_t NUM_CAN_MSGS;

void stop_charging(void);
void start_charging(void);
void clear_faults(int id);
void load_config_from_flash();

extern uint8_t mac[6];

// extern bool chargingStoppedRecivedLeft;
// extern bool chargingStoppedRecivedRight;

extern atomic_bool chargingStoppedReceivedLeft;
extern atomic_bool chargingStoppedReceivedRight;
extern atomic_bool isRfidTapped;

extern atomic_bool came309;
extern atomic_bool came709;

extern atomic_bool chargingStartReceivedLeft;
extern atomic_bool chargingStartReceivedRight;

extern atomic_bool verifyLeftFault;
extern atomic_bool verifyRightFault;
extern atomic_bool verifyAllStationFault;
extern atomic_bool verifyGunsAndStationsFault;
extern atomic_bool powerUpdatedLeft;
extern atomic_bool powerUpdatedRight;


extern atomic_bool leftVehicleIDZero;
extern atomic_bool rightVehicleIDZero;

extern atomic_bool rightEnergyInitialize;
extern atomic_bool leftEnergyInitialize;

extern atomic_bool isCanAvailable;

// Global command data (initialize once)
extern uint8_t can_681_data[8];  // Persistent command buffer for ID 0x681
extern uint8_t can_682_data[8];

// Declare as extern (shared globals)
// Declare as extern (shared globals)
extern char wifi_name[32];  // Fixed-size buffers instead of pointers
extern char wifi_pass[64];  // Adjust sizes according to your needs
void update_wifi_cred(const char *new_name, const char *new_pass);
void load_config_from_flash();

typedef struct {
    uint16_t size;          // Size in words (2 bytes each)
    uint16_t addr_words[2]; // Address words (little-endian)
    uint8_t *data;          // Pointer to block data
} fw_block_t;

typedef struct {
    bool fw_update_start;
    bool fw_update_in_progress;
    char fw_url[2048];
    bool can_normal_processing;  
    int total_blocks;
    uint32_t entry_point;
    fw_block_t blocks[MAX_FW_BLOCKS];  // Now using the properly defined type
} GlobalState;

extern GlobalState gstate;
extern char firmwareVersion[16];

#endif // GLOBALS_H
