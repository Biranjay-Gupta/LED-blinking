#include "globals.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include <stdatomic.h>

// GunData guns[2] = {0};


// CAN_Message canMessages[] = {
//     [obj_vSECC_CMS_301] = {vSECC_CMS_301, vSECC_CMS_301, 8, {0}},
//     [obj_vSECC_CMS_303] = {vSECC_CMS_303, vSECC_CMS_303, 8, {0}},
//     [obj_vSECC_CMS_304] = {vSECC_CMS_304, vSECC_CMS_304, 8, {0}},
//     [obj_vSECC_CMS_308] = {vSECC_CMS_308, vSECC_CMS_308, 8, {0}},
//     [obj_vSECC_CMS_30A] = {vSECC_CMS_30A, vSECC_CMS_30A, 8, {0}},
//     [obj_vSECC_CMS_30B] = {vSECC_CMS_30B, vSECC_CMS_30B, 8, {0}},
//     [obj_vSECC_CMS_701] = {vSECC_CMS_701, vSECC_CMS_701, 8, {0}},
//     [obj_vSECC_CMS_703] = {vSECC_CMS_703, vSECC_CMS_703, 8, {0}},
//     [obj_vSECC_CMS_704] = {vSECC_CMS_704, vSECC_CMS_704, 8, {0}},
//     [obj_vSECC_CMS_708] = {vSECC_CMS_708, vSECC_CMS_708, 8, {0}},
//     [obj_vSECC_CMS_70A] = {vSECC_CMS_70A, vSECC_CMS_70A, 8, {0}},
//     [obj_vSECC_CMS_70B] = {vSECC_CMS_70B, vSECC_CMS_70B, 8, {0}},
// };

const size_t NUM_CAN_MSGS = 27;

SemaphoreHandle_t gun_mutexes[NUM_GUNS];
QueueHandle_t gun_queues[NUM_GUNS];

// initially the charging station will not send anything 
// so initially it is saying that i got stopcharging and now no need to ask for stop charging from station so don't transmit for stop charging

atomic_bool chargingStoppedReceivedLeft = ATOMIC_VAR_INIT(true);   // recived from station
atomic_bool chargingStoppedReceivedRight = ATOMIC_VAR_INIT(true);  //recived from station


atomic_bool chargingStartReceivedLeft = ATOMIC_VAR_INIT(true);   // recived from station
atomic_bool chargingStartReceivedRight = ATOMIC_VAR_INIT(true);  //recived from station

char current_id_tag[32] = {0};

atomic_bool isRfidTapped = ATOMIC_VAR_INIT(false);  //recived from station

/*
we have four case:
1) only left gun check
2) only right gun check
3) only total station check
4) all guns and total station check
*/

atomic_bool verifyLeftFault             = ATOMIC_VAR_INIT(true);
atomic_bool verifyRightFault            = ATOMIC_VAR_INIT(true);
atomic_bool verifyAllStationFault       = ATOMIC_VAR_INIT(true);
atomic_bool verifyGunsAndStationsFault  = ATOMIC_VAR_INIT(true);
atomic_bool powerUpdatedLeft            = ATOMIC_VAR_INIT(true);
atomic_bool powerUpdatedRight           = ATOMIC_VAR_INIT(true);

atomic_bool came309  = ATOMIC_VAR_INIT(false);  
atomic_bool came709  = ATOMIC_VAR_INIT(false);  


//bool for vehicle id do to zero

atomic_bool leftVehicleIDZero   = ATOMIC_VAR_INIT(true);
atomic_bool rightVehicleIDZero  = ATOMIC_VAR_INIT(true);

atomic_bool rightEnergyInitialize   = ATOMIC_VAR_INIT(false);
atomic_bool leftEnergyInitialize    = ATOMIC_VAR_INIT(false);


atomic_bool isCanAvailable = ATOMIC_VAR_INIT(false);

uint8_t mac[6] = {0};


int32_t group_id = 0;
int32_t station_id = 0;
int32_t location_id = 0;
int32_t station_power_kw_left = 0;
int32_t station_power_kw_right = 0;
// Initialize with empty strings
char wifi_name[32] = "";  // No more strdup issues
char wifi_pass[64] = "";  // Simple initialization


int32_t STATION_ID = 0;



// Initialize once (persists between function calls)
uint8_t can_681_data[8] = {0x00};
uint8_t can_682_data[8] = {0x00};


GlobalState gstate = {
    .fw_update_start = false,
    .fw_update_in_progress = false,
};


// Initialize the global variable
char firmwareVersion[16] = "00.00.00.00";