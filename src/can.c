#include "can.h"
#include "esp_log.h"
#include <stdio.h>
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "freertos/queue.h"
#include "globals.h"
#include <math.h> 
#include "esp_timer.h"
#include "ws2812b.h"
#define TAG "CAN"
#define CAN_RX_GPIO GPIO_NUM_15
#define CAN_TX_GPIO GPIO_NUM_16
#define CAN_BAUD_RATE TWAI_TIMING_CONFIG_125KBITS
#define CAN_QUEUE_SIZE 20 // Increased from 5 to handle bursts
#define MUTEX_WAIT_MS 5  // Reduced from 10ms
#define OPERATIONAL_STATUS_OPERATIVE   0x0
#define OPERATIONAL_STATUS_INOPERATIVE 0x1


// Internal prototypes
static void handle_can_message(const twai_message_t *msg);
static inline uint8_t get_gun_index(uint32_t id);





static int64_t last_can_message_time = 0;

const char* energyProcessErrorStrings[] = {
    "Success",
    "Null pointer encountered",
    "Invalid gun side specified",
    "Invalid data length for message",
    "Energy value overflow detected",
    "Negative energy delta detected"
};

GunData gun1;
CAN_Message canMessages[] = {
    [obj_vSECC_CMS_301]         = {vSECC_CMS_301, vSECC_CMS_301, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_617]          = {CMSTOIOT_617, CMSTOIOT_617, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_603]          = {CMSTOIOT_603, CMSTOIOT_603, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_604]          = {CMSTOIOT_604, CMSTOIOT_604, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_605]          = {CMSTOIOT_605, CMSTOIOT_605, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_606]          = {CMSTOIOT_606, CMSTOIOT_606, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_607]          = {CMSTOIOT_607, CMSTOIOT_607, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_608]          = {CMSTOIOT_608, CMSTOIOT_608, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x12345678}},
};

static void reset_gun_data_after_disconnect(GunData* data);

void can_app_start(void)
{
    // Loop through all guns and initialize their mutexes and queues
    for (int i = 0; i < NUM_GUNS; i++) {

         // Create a mutex for each gun to allow safe concurrent access
        gun_mutexes[i] = xSemaphoreCreateMutex();

        //check if creation failed
        if (gun_mutexes[i] == NULL) {
            ESP_LOGE(TAG, "Failed to create mutex for Gun %d", i);   // LOGE will print the Error log
            return;  // Abort initialization if mutex fails
        }

        gun_queues[i] = xQueueCreate(CAN_QUEUE_SIZE, sizeof(GunData));
        
        if (gun_queues[i] == NULL) {
            ESP_LOGE(TAG, "Failed to create queue for Gun %d", i);
            return;
        }
    }

    gpio_set_direction(GPIO_NUM_48, GPIO_MODE_OUTPUT);

    gpio_set_level(GPIO_NUM_48, 0);
    gpio_set_level(GPIO_NUM_4, 1);

    // twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_RX_GPIO, CAN_TX_GPIO, TWAI_MODE_NORMAL);   //old esp
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, TWAI_MODE_NORMAL);   //new esp
    twai_timing_config_t t_config = CAN_BAUD_RATE();

    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
    ESP_ERROR_CHECK(twai_start());

    uint32_t alerts = TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_OFF;
    ESP_ERROR_CHECK(twai_reconfigure_alerts(alerts, NULL));

    gpio_set_level(GPIO_NUM_4, 0);
    //ESP_LOGI(TAG, "CAN initialized successfully.");
}

void can_receive_task(void *pvParameters)
{
    twai_message_t msg;
    TickType_t rightTimerLastTick = xTaskGetTickCount(); // Initialize with current tick
    TickType_t faultVerifyTimer = xTaskGetTickCount(); // Initialize with current tick
    TickType_t toggleTimer = xTaskGetTickCount();       
    const TickType_t retryInterval = pdMS_TO_TICKS(1000); // Define interval once
    bool toggler = false;
    
    ws2812b_start_task();



    while (1) {
        gpio_set_level(GPIO_NUM_5, 1);
        TickType_t currentTick = xTaskGetTickCount();

        if (gstate.fw_update_start && !gstate.fw_update_in_progress) {
            firmware_update();
        }
        
        if (currentTick - toggleTimer >= retryInterval) {
            toggleTimer = currentTick;
            toggler = !toggler;
        }

        
        
        // Right gun retransmission check 
        if (currentTick - rightTimerLastTick >= retryInterval) {
            rightTimerLastTick = currentTick;

            
            if (!atomic_load(&chargingStoppedReceivedRight)) {  
                if(toggler==true){
                stop_charging();
                }
            }else if (!atomic_load(&chargingStartReceivedRight)) {  
                if(toggler==true){
                start_charging();
                }
            }
        }


        // Original CAN receive logic (unchanged)
        esp_err_t ret = twai_receive(&msg, pdMS_TO_TICKS(1000));
        if (ret == ESP_OK) {
            // printf("Message recived");
            handle_can_message(&msg);
                store_can_data(&gun1, msg.identifier, msg.data);
            isCanAvailable = true;
        } else if (ret != ESP_ERR_TIMEOUT) {
            
        }
        check_can_availability();
        gpio_set_level(GPIO_NUM_5, 0);
    }
}

esp_err_t can_send_message(uint32_t identifier, uint8_t *data, uint8_t data_length) {
    printf("Attempting to send message. ID: 0x%" PRIx32 ", Data Length: %d\n", identifier, data_length);
    twai_message_t message;
    message.identifier = identifier;
    message.flags = TWAI_MSG_FLAG_NONE;  // Standard frame (11-bit ID)
    message.data_length_code = (data_length <= 8) ? data_length : 8;
    memcpy(message.data, data, message.data_length_code);



    esp_err_t result = twai_transmit(&message, pdMS_TO_TICKS(1000));
    
    if (result == ESP_OK) {
        // ESP_LOGI(TAG, "Message sent successfully. ID: 0x%" PRIx32, identifier);
    } else {
        // ESP_LOGE(TAG, "Failed to send message. Error: 0x%x", result);
    }
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "CAN transmit failed: 0x%x", result);
        // Add recovery logic here
            can_recover_bus();
        
    }
    return result;
}

esp_err_t can_send_message_for_bootloading(uint32_t identifier, uint8_t *data, uint8_t data_length) {
    // ESP_LOGI(TAG, "Data to send: %02X %02X %02X %02X %02X %02X %02X %02X", 
    //          data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]);

    twai_message_t message;
    message.identifier = identifier;
    
    // Enable 29-bit extended identifier
    message.flags = TWAI_MSG_FLAG_EXTD;

    message.data_length_code = (data_length <= 8) ? data_length : 8;
    memcpy(message.data, data, message.data_length_code);

    esp_err_t result = twai_transmit(&message, pdMS_TO_TICKS(10));
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "Send failed: 0x%x", result);
    }
    return result;
}


static void handle_can_message(const twai_message_t *msg)
{

    // Update the last message time
    last_can_message_time = esp_timer_get_time();
    size_t msg_index = NUM_CAN_MSGS;
    bool mutex_acquired = false;

    // Attempt to match the incoming CAN ID with our known CAN message list
    for (size_t i = 0; i < NUM_CAN_MSGS; i++) {
        // can messagee[i].data = {0}
                if (canMessages[i].id == msg->identifier) {
            memcpy(canMessages[i].data, msg->data, msg->data_length_code);
            // check for can message and what is my value
            msg_index = i;
            
            break;
        }
        // printf("Out side if condition");
    }
   
    if (msg_index == NUM_CAN_MSGS) {
        // Only log unknown IDs at debug level to reduce noise
        // ESP_LOGD(TAG, "Unknown CAN ID: 0x%03" PRIx32, msg->identifier);
        return;
    }

    const uint8_t gun_idx = get_gun_index(msg->identifier);
    
    // Try to acquire mutex with shorter timeout
    if (xSemaphoreTake(gun_mutexes[gun_idx], pdMS_TO_TICKS(MUTEX_WAIT_MS)) != pdTRUE) {
        ESP_LOGW(TAG, "Timeout acquiring mutex for Gun %d", gun_idx);
        return;
    }
    mutex_acquired = true;

    

    // Process the message
    // GunData *gun = &guns[gun_idx];
    // const CAN_Message *can_msg = &canMessages[msg_index];

    
    switch (msg->identifier){
        case vSECC_CMS_301:
            process_vSECC_CMS_301(&gun1, &canMessages[obj_vSECC_CMS_301]);
            break;
        case CMSTOIOT_617:
            process_CMSTOIOT_617(&gun1, &canMessages[obj_CMSTOIOT_617]);
            break;
        case CMSTOIOT_61D:
            process_CMSTOIOT_61D(&gun1, &canMessages[obj_CMSTOIOT_61D], 1);  // Right gun
            break;
        case CMSTOIOT_603:
            process_CAN_603_Voltage(&gun1, &canMessages[obj_CMSTOIOT_603]);
            break;
        case CMSTOIOT_604:
            process_CAN_604_Current(&gun1, &canMessages[obj_CMSTOIOT_604]);
            break;
        case CMSTOIOT_605:
            process_CAN_605_Energy(&gun1, &canMessages[obj_CMSTOIOT_605]);
            break;
        case CMSTOIOT_606:
            process_CAN_606_PowerFreq(&gun1, &canMessages[obj_CMSTOIOT_606]);
            
        break;
        default:
            break;
    }

    if (xQueueSend(gun_queues[0], &gun1, 0) != pdPASS) {
        // ESP_LOGW(TAG, "Queue full for Gun %d", i);
    }
    
    gpio_set_level(GPIO_NUM_3, 0);

    // Release mutex if acquired
    if (mutex_acquired) {
        xSemaphoreGive(gun_mutexes[gun_idx]);

    }

}


static inline uint8_t get_gun_index(uint32_t id)
{
    return 0; 
}




/* ================================
   PUBLIC COLOR SET API
================================= */

void ws2812b_set_color(uint8_t r, uint8_t g, uint8_t b)
{
    if (led_queue)
    {
        led_color_t color = {r, g, b};
        xQueueSend(led_queue, &color, 0);
    }
}




void stop_charging(void)
{
    // If STOP already acknowledged, do nothing
    if (atomic_load(&chargingStoppedReceivedRight)) {
        return;
    }

    uint8_t data[8] = {0};

    // STOP = 0x01
    data[0] = 0x01;

    can_send_message(0x681, data, 8);
}

void start_charging(void)
{
    printf("Attempting to send START command...\n");
    // If START already acknowledged, do nothing
    if (atomic_load(&chargingStartReceivedRight)) {
        return;
    }

    uint8_t data[8] = {0};

    // START = 0x02
    data[0] = 0x02;

    can_send_message(0x681, data, 8);
}


void process_vSECC_CMS_301(GunData* gun, CAN_Message* msg)
{
    if (!gun || !msg) return;

    uint8_t* d = msg->data;

    // ---- Status bits ----
    gun->targetContactorsStatus = (d[0] >> 0) & 0x01;
    gun->evConnectionStatus     = (d[0] >> 1) & 0x07;
    gun->stopcharger            = (d[0] >> 4) & 0x01;

    printf("Received 0x301: targetContactorStatus=%d, evConnectionStatus=%d, stopcharger=%d\n",
           gun->targetContactorsStatus, gun->evConnectionStatus, gun->stopcharger);

    // ---- CP Line Voltage (float) ----
    float cpVoltage;
    memcpy(&cpVoltage, &d[1], sizeof(float));   // little-endian assumed
    gun->cpLineVoltage = cpVoltage;

    // ---- CP Line Duty ----
    uint16_t duty = (uint16_t)d[5] | ((uint16_t)d[6] << 8);
    gun->cpLineDuty = duty;

    // ---- Charging state handling (same logic as before) ----
    switch (gun->evConnectionStatus) {

        case EV_DISCONNECTED:
            chargingStoppedReceivedRight = true;
            chargingStartReceivedRight   = true;
            memset(current_id_tag, 0, sizeof(current_id_tag));
            reset_gun_data_after_disconnect(gun);
            break;

        case EV_CHARGING:
            chargingStartReceivedRight   = true;
            //make sure that current_id_tag = empty string when charging starts and isRfidTapped is false
            memset(current_id_tag, 0, sizeof(current_id_tag));
            atomic_store(&isRfidTapped, false);
            break;

        case EV_POST_CHARGE:
            //make sure that current_id_tag = empty string when charging starts
            memset(current_id_tag, 0, sizeof(current_id_tag));
            atomic_store(&isRfidTapped, false);
            chargingStoppedReceivedRight = true;
            chargingStartReceivedRight   = true;
            gun->isChargingDone = true;
            break;

        default:
            break;
    }
}


void process_CAN_603_Voltage(GunData* gun, CAN_Message* msg)
{
    if (!gun || !msg) return;

    uint8_t* d = msg->data;

    gun->phaseAVoltage = ((uint16_t)d[0] | (d[1] << 8));
    gun->phaseBVoltage = ((uint16_t)d[2] | (d[3] << 8));
    gun->phaseCVoltage = ((uint16_t)d[4] | (d[5] << 8));
}


void process_CAN_604_Current(GunData* gun, CAN_Message* msg)
{
    if (!gun || !msg) return;

    uint8_t* d = msg->data;

    gun->phaseACurrent = ((uint16_t)d[0] | (d[1] << 8));
    gun->phaseBCurrent = ((uint16_t)d[2] | (d[3] << 8));
    gun->phaseCCurrent = ((uint16_t)d[4] | (d[5] << 8));
}


void process_CAN_605_Energy(GunData* gun, CAN_Message* msg)
{
    if (!gun || !msg) return;

    uint8_t* d = msg->data;

    gun->phaseAEnergy = 
    ((uint32_t)d[0] |
    ((uint32_t)d[1] << 8) |
    ((uint32_t)d[2] << 16) |
    ((uint32_t)d[3] << 24)) / 1000.0f;

    gun->phaseBEnergy = ((uint16_t)d[2] | (d[3] << 8)) / 1000.0f;
    gun->phaseCEnergy = ((uint16_t)d[4] | (d[5] << 8)) / 1000.0f;
}


void process_CAN_606_PowerFreq(GunData* gun, CAN_Message* msg)
{
    if (!gun || !msg) return;

    uint8_t* d = msg->data;

  gun->phaseAActivePower =
    ((uint32_t)d[0] |
    ((uint32_t)d[1] << 8) |
    ((uint32_t)d[2] << 16) |
    ((uint32_t)d[3] << 24)) / 1000.0f;


    gun->phaseBActivePower = ((uint16_t)d[2] | (d[3] << 8)) * 0.1f;
    gun->phaseCActivePower = ((uint16_t)d[4] | (d[5] << 8)) * 0.1f;
    gun->frequency         = ((uint16_t)d[6] | (d[7] << 8)) * 0.01f;
}


void process_CAN_617_Fault(GunData* gun, CAN_Message* msg)
{
    if (!gun || !msg) return;

    uint16_t raw = (uint16_t)msg->data[0] | ((uint16_t)msg->data[1] << 8);

    gun->faultVoltage   = (raw >> 0) & 0x01;
    gun->faultCurrent   = (raw >> 1) & 0x01;
    gun->faultFrequency = (raw >> 2) & 0x01;
    gun->faultNoPower   = (raw >> 3) & 0x01;
}


void process_CMSTOIOT_617(GunData* gun, CAN_Message* msg) {
    if (!gun || !msg) return;

    uint8_t data_copy[8];
    memcpy(data_copy, msg->data, 8);

    data_copy[1] &= ~(1 << 4);
    data_copy[5] &= ~(1 << 4);
    data_copy[0] &= ~(1 << 5);
    data_copy[5] &= ~(1 << 3);


    memcpy(gun->fault_raw_bytes, data_copy, 8);
    memcpy(gun->faultData.raw_bytes, data_copy, 8);

    snprintf(gun->fault_hex_string, sizeof(gun->fault_hex_string),
             "%02X%02X%02X%02X%02X%02X%02X%02X",
             data_copy[0], data_copy[1], data_copy[2], data_copy[3],
             data_copy[4], data_copy[5], data_copy[6], data_copy[7]);
}


void process_CMSTOIOT_61D(GunData* gun, CAN_Message* msg, uint8_t gun_side) {
    // Input validation
    if (gun == NULL || msg == NULL) {
        printf("ERROR: %s\n", energyProcessErrorStrings[1]); 
        return;
    }



    
    // Check gun_side is valid
    if (gun_side != 1 && gun_side != 2) {
        printf("ERROR: %s (%d)\n", 
               energyProcessErrorStrings[2], 
               gun_side);
        return;
    }

    // Common variables
    uint64_t newEnergy = 0;
    // bool energyValid = true;

    if (gun_side == 1) {
        // Process side 1 data (bytes 0-3)
        for (int i = 0; i < 4; i++) {
            newEnergy |= ((uint64_t)msg->data[i] << (i * 8));
        }
        gun->diffEnergyFromCAN = (newEnergy)/1000.0;
    } 
    else {
        newEnergy = 0;
        for (int i = 4; i < 8; i++) {
            newEnergy |= ((uint64_t)msg->data[i] << ((i - 4) * 8));
        }
        gun->diffEnergyFromCAN = (newEnergy)/1000.0;
    }
}

void process_CMSTOIOT_60A(GunData* gun, CAN_Message* msg)
{
    if (gun == NULL || msg == NULL) {
        return;
    }

    uint8_t* d = msg->data;

    // ---- Right side measurements ----
    uint16_t voltageR =  (uint16_t)d[0]
                       | ((uint16_t)d[1] << 8);

    uint16_t currentR =  (uint16_t)d[2]
                       | ((uint16_t)d[3] << 8);

    // ---- Left side measurements ----
    uint16_t voltageL =  (uint16_t)d[4]
                       | ((uint16_t)d[5] << 8);

    uint16_t currentL =  (uint16_t)d[6]
                       | ((uint16_t)d[7] << 8);

    // ---- Scaling (adjust if firmware says otherwise) ----
    gun->totalMeasuredVoltageR = voltageR * 0.1f;   // volts
    gun->totalMeasuredCurrentR = currentR * 0.1f;   // amps

    gun->totalMeasuredVoltageL = voltageL * 0.1f;
    gun->totalMeasuredCurrentL = currentL * 0.1f;
}


static void reset_gun_data_after_disconnect(GunData* data) {

    
    uint8_t data_bytes[8] = {0};

    if(data->gun_index == 0){
        set_charger_tx_data(data, 0x306, data_bytes);
        set_charger_tx_data(data, 0x309, data_bytes);
        set_charger_tx_data(data, 0x681, data_bytes);
    }else {
        set_charger_tx_data(data, 0x706, data_bytes);
        set_charger_tx_data(data, 0x709, data_bytes);
        set_charger_tx_data(data, 0x681, data_bytes);
    }
    


    // data->limitPowerMax = 0;
    data->measuredVoltage = 0;
    data->measuredCurrent = 0;
    data->diffEnergyFromCAN = 0;



}

// Function to check CAN availability
void check_can_availability() {
    int64_t current_time = esp_timer_get_time();
    if (isCanAvailable && (current_time - last_can_message_time > 5000000)) { // 5 seconds in microseconds
        isCanAvailable = false;
        printf("CAN bus not available - no messages for 5 seconds\n");
    }
}



void store_can_data(GunData* gun, uint32_t can_id, uint8_t* data) {
    int index = -1;

    switch (can_id) {
        // From 0x301 to 0x30E (index 0 to 13)
        case 0x301: index = 0; break;
        case 0x617: index = 1; break;
        case 0x601: index = 2; break;
        case 0x602: index = 3; break;
        case 0x603: index = 4; break;
        case 0x604: index = 5; break;
        case 0x605: index = 6; break;
        case 0x606: index = 7; break;
        case 0x681: index = 5; break;
        default: return;
    }

    gun->slots[index].can_id = can_id;
    memcpy(gun->slots[index].data, data, 8);
}

void can_recover_bus(void) {
    ESP_LOGI(TAG, "Attempting CAN bus recovery");
    
    // Stop the driver
    twai_stop();
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Reinstall driver
    twai_driver_uninstall();
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Reinitialize
    can_app_start();
    ESP_LOGI(TAG, "CAN bus recovery completed");
}

void set_charger_tx_data(GunData* gun, uint32_t can_id, uint8_t* data) {
    int index = get_can_index(can_id);
    set_gun_slot(gun, index, can_id, data);
}


void set_gun_slot(GunData* gun, int index, uint32_t can_id, uint8_t* data) {
    if (index < 0 || index >= 62) return;
    gun->slots[index].can_id = can_id;
    memcpy(gun->slots[index].data, data, 8);
}


int get_can_index(uint32_t can_id) {
    if (can_id == 0x681) {
        // printf("CAN ID 0x681 mapped to index 61\n");
        return 61;
    }
    if (can_id == 0x709)
        return 22;
    else if (can_id == 0x706)
        return 19;
    else if (can_id >= 0x301 && can_id <= 0x30E)
        return can_id - 0x301;  // 0..13
   
    else
        return -1;
}
