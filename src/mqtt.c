#include "mqtt.h"
#include "can.h"
#include "esp_log.h"
#include <string.h>
#include "gpio.h"
#include "driver/gpio.h"
#include "globals.h"
#include "cJSON.h"
#include <time.h> 
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "display.h"
#include <math.h>
#include <string.h>
#include "esp_random.h"
#include "version.h"
#include "wifi.h"
#include "esp_https_ota.h"
#include "esp_http_client.h"
#include "esp_ota_ops.h"
#include "esp_crt_bundle.h"

#define MIN_PUBLISH_INTERVAL_MS 1000 


#define MQTTGRAPHPIN GPIO_NUM_4
#define TAG "MQTT_EXAMPLE"
// #define STATION_ID stationID
// #define GROUP_ID 1
#define LOCATION_ID 1
#define HEARTBEAT_INTERVAL_MS 1000
// double energyTansferedSoFar = 0;
// int energyTimer = 0;
// uint64_t lastEnergyUpdateTime = 0;



static char storedRightVehicleId[32] = "";

#define SLOW_CHARGING 1
#define FAST_CHARGING 2
#define NO_CHARGING   0

#define AVAILABLE_FAST  0
#define AVAILABLE_SLOW  1
#define NOT_AVAILABLE   1
#define FAULTY_GUN      3

bool isRightGunFaulty = false;
bool isLeftGunFaulty = false;
bool idGeneratedRight = false;
char mac_str[18];



int leftChargingAvailable = AVAILABLE_FAST;
int rightChargingAvailable = AVAILABLE_FAST;

typedef struct {
    bool inProgress;
    uint8_t startSoc;
    int64_t startTimeUs;
    int estimatedTime;
    int perPercentTime;
    bool isEstimatedDone;
} SocEstimationTracker;

static SocEstimationTracker rightGunTracker = {0};


// int temp = 0;
// Global variables for rate limiting
static uint64_t last_publish_time_right_vehicle = 0;
static uint64_t last_publish_time_right_heartbeat = 0;

int estimatedTimeTOFullSocRight = 0;

// extern char current_id_tag[32];
static char rfidDataHex[32] = {0};


// Energy tracking for right gun
double energyTansferedSoFarRight = 0;
int energyTimerRight = 0;
uint64_t lastEnergyUpdateTimeRight = 0;
char lastRightVehicleId[32] = "";
TickType_t rightDisconnectTime = 0;
bool rightDisconnected = false;
uint8_t lastRightSoc = 0;
double lastRightDeltaEnergy = 0;

double lastRightEnergy = 0;

int lastRightEvConnection = 0;


bool showReconnect = false;


#define STRINGIFY(x) #x
#define TOSTRING(x) STRINGIFY(x)



// Declare globally (in mqtt.c or a common file)
char TOPIC_RIGHT_HEARTBEAT[100];
char TOPIC_RIGHT_VEHICLE[100];




static esp_mqtt_client_handle_t client;
// static int get_charging_station_status(int ev_connection_status);
// static void update_charging_station_status(int ev_connection_status, int ev_charging_status, int* gun_status);
// static void update_display_screen(int charging_status, int* screen);
void process_incoming_message(const char* topic, int topic_len, const char* data, int data_len);
void mqtt_subscribe_to_topics(void);
void handle_mqtt_stop_command(int);
void handle_mqtt_start_command(int);
void handle_fault_status_command(int);
double energyTransferEstimation(double *vol, double *curr, int gun_side);

void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data);
// static cJSON* create_vehicle_status_json(const GunData* data, const char* gun_side, double energy);
static cJSON* create_vehicle_status_json(const GunData* data, const char* gun_side, double energy, int energyTimer, int lastSoc, const char* lastVehicleId, double lastMesauredDeltaEnergy, bool shouldReconnect, bool isGunFaulty, double persistantEnergy);
static cJSON* create_heartbeat_json(const GunData* data, const char* gun_side, int charging_status, 
        int screen, double energy, const char* session_id, int energyTimer, int lastSoc, const char* lastVehicleId, double lastMesauredDeltaEnergy, int AvaibleChargingType, int estimatedTimeTOFullSoc, double persistantEnergy);
static void publish_json(cJSON* doc, const char* topic);
void mqtt_publish(const char *topic, const char *message);
void generate_uuid(char *uuid);
static void reset_gun_data_after_disconnect(GunData* data, int gunId);
void update_group_id(int32_t new_id);
void update_station_id(int32_t new_id);
void update_location_id(int32_t new_id);
esp_err_t save_config_value_to_flash(const char *key, int32_t value);
void build_mqtt_topics(int station_id);
// void update_wifi_cred(const char *wifi_name, const char *wifi_pass);
esp_err_t save_string_to_flash(const char *key, const char *value);
char generatedVehicleId[32];


void build_mqtt_topics(int station_id) {


    snprintf(TOPIC_RIGHT_HEARTBEAT, sizeof(TOPIC_RIGHT_HEARTBEAT),
             "tetra/charging_station/%d/heart_beat/yin", station_id);

    snprintf(TOPIC_RIGHT_VEHICLE, sizeof(TOPIC_RIGHT_VEHICLE),
             "tetra/charging_station/%d/vehicle_status/yin", station_id);
}



void mqtt_app_start(void) {

    char client_id[64];
    if (station_id > 0) {
        snprintf(client_id, sizeof(client_id), "tetra_prod%" PRId32, station_id);
    } else {
        // fallback: use MAC address or random id  mac_str
        snprintf(client_id, sizeof(client_id), "tetra_prod_%s", mac_str);
        
    }
    

    esp_mqtt_client_config_t mqtt_cfg = {
        // .broker.address.uri = "mqtt://192.168.31.45:1883",
        .broker.address.uri = "mqtt://35.200.152.30:1883",      //prod
        .credentials.client_id = client_id,
    };

    client = esp_mqtt_client_init(&mqtt_cfg);
    esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(client);
    build_mqtt_topics(station_id);
    mqtt_subscribe_to_topics();
}





/* MQTT Event Handler */
void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data) {
    esp_mqtt_event_handle_t event = event_data;

    switch (event->event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "MQTT Connected");
            mqtt_subscribe_to_topics();
            break;
        case MQTT_EVENT_DISCONNECTED:
            //ESP_LOGI(TAG, "MQTT Disconnected");
            break;
        case MQTT_EVENT_PUBLISHED:
            //ESP_LOGI(TAG, "Message published (msg_id=%d)", event->msg_id);
            break;
        case MQTT_EVENT_ERROR:
            ESP_LOGE(TAG, "MQTT Error");
            break;
        case MQTT_EVENT_DATA:
            ESP_LOGI(TAG, "MQTT_EVENT_DATA");
            printf("TOPIC=%.*s\r\n", event->topic_len, event->topic);
            printf("DATA=%.*s\r\n", event->data_len, event->data);
            process_incoming_message(event->topic, event->topic_len, event->data, event->data_len);
            break;
        default:
            break;
    }
}


void mqtt_publish(const char *topic, const char *message) {
    if (client == NULL) {
        ESP_LOGE(TAG, "MQTT client is not initialized");
        return;
    }

    // ESP_LOGI(TAG, "Publishing to topic: %s | Message: %s", topic, message);

    int msg_id = esp_mqtt_client_publish(client, topic, message, strlen(message), 0, 0);
    if (msg_id < 0) {
        ESP_LOGE(TAG, "Failed to publish to %s", topic);
    }
}




    static cJSON* create_heartbeat_json(const GunData* data, const char* gun_side, int charging_status, 
        int screen, double energy, const char* session_id, int energyTimer, int lastSoc, const char* lastVehicleId, double lastMesauredDeltaEnergy, int AvaibleChargingType, int estimatedTimeTOFullSoc, double persistantEnergy) {
    cJSON* doc = cJSON_CreateObject();
    if (!doc) return NULL;

    // float energy_rate = data->phaseCEnergy;
    if(charging_status == 3){
        charging_status = 2;
    }

    // if(data->chargingMode == 2){
    //     lastMesauredDeltaEnergy = 
    // }

    // printf("sending vehicle id value %s \n", storedRightVehicleId);
  
    double final_energy = (data->phaseAEnergy)/1000;

/* Basic heartbeat data */
    cJSON_AddStringToObject(doc, "type", "heart_beat");
    cJSON_AddStringToObject(doc, "vehicle_id", storedRightVehicleId);

    cJSON_AddStringToObject(doc, "session_id", session_id);
    // cJSON_AddNumberToObject(doc, "total_energy_delivered", lastMesauredDeltaEnergy);
    cJSON_AddNumberToObject(doc, "total_energy_delivered", final_energy);
    cJSON_AddNumberToObject(doc, "persistant_energy", final_energy);  
    // cJSON_AddNumberToObject(doc, "total_energy_delivered", lastMesauredDeltaEnergy);
    cJSON_AddNumberToObject(doc, "station_id", station_id);
    cJSON_AddStringToObject(doc, "gun_id", gun_side);
    cJSON_AddNumberToObject(doc, "charging_station_status", charging_status);
    cJSON_AddNumberToObject(doc, "display_screen", screen); 
    cJSON_AddNumberToObject(doc, "voltage", data->phaseAVoltage);
    cJSON_AddNumberToObject(doc, "current", data->phaseACurrent);
    cJSON_AddNumberToObject(doc, "energyTimer", energyTimer);
    cJSON_AddNumberToObject(doc, "energy_rate", data->phaseAEnergy);
    cJSON_AddNumberToObject(doc, "charging_gun_status", AvaibleChargingType); 
    cJSON_AddNumberToObject(doc, "location_id", location_id);
    cJSON_AddNumberToObject(doc, "group_id", group_id);
    cJSON_AddStringToObject(doc, "faults_hex", data->fault_hex_string);
    cJSON_AddBoolToObject(doc, "is_rfid_tapped", atomic_load(&isRfidTapped));
    cJSON_AddStringToObject(doc, "rfid_data_hex", rfidDataHex);

return doc;
}

static cJSON* create_vehicle_status_json(const GunData* data, const char* gun_side, double energy, int energyTimer, int lastSoc, const char* lastVehicleId, double lastMesauredDeltaEnergy, bool shouldReconnect, bool isGunFaulty, double persistantEnergy) {
    cJSON* doc = cJSON_CreateObject();
    if (!doc) return NULL;

    // printf("sending vehicle id value %s \n", storedRightVehicleId);

    // if(charging_status == 3){
    //     charging_status == 2;
    // }
// print persistance energy and phaseCActivePower using
    // printf("persistantEnergy: %f, phaseCActivePower: %f\n", persistantEnergy, data->phaseCActivePower);

    // float energy_rate = data->phaseCEnergy;
    //93820462384145
    double final_energy = (data->phaseAEnergy)/1000;
    cJSON_AddStringToObject(doc, "type", "vehicle_status"); 
    cJSON_AddNumberToObject(doc, "ev_connection_status", data->evConnectionStatus);
    // cJSON_AddNumberToObject(doc, "vehicle_id", lastVehicleId); 
    cJSON_AddStringToObject(doc, "vehicle_id", storedRightVehicleId);

    cJSON_AddStringToObject(doc, "version", IOT_VERSION_STRING);
    cJSON_AddNumberToObject(doc, "energy_delivered", final_energy);
    cJSON_AddNumberToObject(doc, "station_id", station_id);
    cJSON_AddStringToObject(doc, "gun_id", gun_side);
    cJSON_AddNumberToObject(doc, "soc", lastSoc);
    cJSON_AddNumberToObject(doc, "voltage", data->phaseAVoltage);
    cJSON_AddNumberToObject(doc, "total_energy_delivered", final_energy);
    cJSON_AddNumberToObject(doc, "persistant_energy", final_energy);
    cJSON_AddNumberToObject(doc, "current", data->phaseACurrent);
    cJSON_AddNumberToObject(doc, "energy_rate", data->phaseAEnergy);
    cJSON_AddNumberToObject(doc, "energyTimer", energyTimer);
    cJSON_AddBoolToObject(doc, "should_reconnect", shouldReconnect);
    cJSON_AddBoolToObject(doc, "is_rfid_tapped", atomic_load(&isRfidTapped));
    cJSON_AddStringToObject(doc, "rfid_data_hex", rfidDataHex);
    cJSON_AddBoolToObject(doc, "isCanAvailable", isCanAvailable);
    cJSON_AddBoolToObject(doc, "isGunFaulty", isGunFaulty);
    cJSON_AddStringToObject(doc, "mac_address", mac_str);
    cJSON_AddStringToObject(doc, "wifi_name", wifi_name);
    cJSON_AddStringToObject(doc, "wifi_pass", wifi_pass);
    cJSON_AddStringToObject(doc, "firmware_version", firmwareVersion);
    //faut
    //  cJSON_AddNumberToObject(doc, "display_screen", screen); 
    cJSON_AddNumberToObject(doc, "voltageA", data->phaseAVoltage);
    cJSON_AddNumberToObject(doc, "voltageB", data->phaseBVoltage);
    cJSON_AddNumberToObject(doc, "voltageC", data->phaseCVoltage);

    cJSON_AddNumberToObject(doc, "currentA", data->phaseACurrent);
    cJSON_AddNumberToObject(doc, "currentB", data->phaseBCurrent);
    cJSON_AddNumberToObject(doc, "currentC", data->phaseCCurrent);

    cJSON_AddNumberToObject(doc, "EneygyA", data->phaseAEnergy);
    cJSON_AddNumberToObject(doc, "EneygyB", data->phaseBEnergy);
    cJSON_AddNumberToObject(doc, "EneygyC", data->phaseCEnergy);

    cJSON_AddNumberToObject(doc, "PowerA", data->phaseAActivePower);
    cJSON_AddNumberToObject(doc, "PowerB", data->phaseBActivePower);
    cJSON_AddNumberToObject(doc, "PowerC", data->phaseCActivePower);

    

    



    cJSON* raw_data_json = cJSON_CreateObject();

    for (int i = 0; i < MAX_CAN_SLOTS; ++i) {
        // We have no is_filled flag, so let's skip empty can_id (0 means empty)
        if (data->slots[i].can_id == 0) continue;

        char id_str[12];
        snprintf(id_str, sizeof(id_str), "%lX", (unsigned long)data->slots[i].can_id);


        char hex_str[3 * MAX_DATA_LENGTH + 1] = {0};  // 8 bytes * 2 chars + null
        for (int j = 0; j < MAX_DATA_LENGTH; ++j) {
            char byte_hex[3];
            snprintf(byte_hex, sizeof(byte_hex), "%02X", data->slots[i].data[j]);
            strcat(hex_str, byte_hex);
        }

        cJSON_AddStringToObject(raw_data_json, id_str, hex_str);
    }

    cJSON_AddItemToObject(doc, "RawDatas", raw_data_json);
    



    
    return doc;
}


// Modified publish_json function with rate limiting
static void publish_json(cJSON* doc, const char* topic) {
    if (!doc || !topic) return;

    uint64_t current_time = esp_timer_get_time() / 2000; // Get time in milliseconds
    uint64_t* last_publish_time = NULL;
    

    if (strcmp(topic, TOPIC_RIGHT_VEHICLE) == 0) {
        last_publish_time = &last_publish_time_right_vehicle;
    } else if (strcmp(topic, TOPIC_RIGHT_HEARTBEAT) == 0) {
        last_publish_time = &last_publish_time_right_heartbeat;
    }

    // Check if enough time has passed since last publish
    if (last_publish_time && (current_time - *last_publish_time) >= MIN_PUBLISH_INTERVAL_MS) {
        char* json_string = cJSON_PrintUnformatted(doc);
        if (json_string) {
            gpio_set_level(GPIO_NUM_6, 1);
            mqtt_publish(topic, json_string);
            gpio_set_level(GPIO_NUM_6, 0);
            free(json_string);
            
            // Update last publish time
            *last_publish_time = current_time;
        }
    }
}



void status_publisher_task(void *pvParameters) {
    GunData rightData;
    while (1) {
        // Process right gun (0x300)
        if(isCanAvailable == false){
            
             // Create and publish vehicle status
             cJSON* vehicle_doc = create_vehicle_status_json(&rightData, "yin", 0.00, 0, 0, 0, lastRightDeltaEnergy, false, true, lastRightEnergy);
             if (vehicle_doc) {
                 publish_json(vehicle_doc, TOPIC_RIGHT_VEHICLE);
                 cJSON_Delete(vehicle_doc);
             }

            

            //create and publish heartbeat
            cJSON* hb_docR = create_heartbeat_json(&rightData, "yin", 0, 1, 
                0, 0, 0, 0, lastRightVehicleId, 0, FAULTY_GUN, 0, lastRightEnergy
            );
            if (hb_docR) {
                publish_json(hb_docR, TOPIC_RIGHT_HEARTBEAT);
                cJSON_Delete(hb_docR);
            }
             
        }
        if (xQueueReceive(gun_queues[0], &rightData, pdMS_TO_TICKS(100)) == pdPASS) {
            gpio_set_level(GPIO_NUM_3, 1);
            double rightEnergy = 0;
            static char right_session_id[37] = "";  // Separate session ID for right gun


            bool shouldReconnect = false;

            if(rightData.evConnectionStatus > lastRightEvConnection){
                lastRightEvConnection = rightData.evConnectionStatus;
            }


        if(rightData.evConnectionStatus == 0){
            lastRightEnergy = 0;
        }

        if (rightData.evConnectionStatus == 1 && idGeneratedRight == false) {

            idGeneratedRight = true;

            generate_vehicle_id(storedRightVehicleId,
                                sizeof(storedRightVehicleId),
                                station_id,
                                "yin");

            strncpy(rightData.vehicleId,
                    storedRightVehicleId,
                    sizeof(rightData.vehicleId) - 1);

            printf("Generated Vehicle ID: %s\n", storedRightVehicleId);
        }


        if (rightData.evConnectionStatus == 1 &&
            idGeneratedRight == true &&
            rightData.vehicleId[0] == '\0' &&
            storedRightVehicleId[0] != '\0') {

            strncpy(rightData.vehicleId,
                    storedRightVehicleId,
                    sizeof(rightData.vehicleId) - 1);

            printf("Restored Vehicle ID: %s\n", rightData.vehicleId);
        }

        


        // print vehicle id
        // printf("Right Gun Vehicle ID: %s\n", rightData.vehicleId);
            // Estimate energy transfer
            rightEnergy = energyTransferEstimation(&rightData.phaseCVoltage, &rightData.phaseCCurrent, 1);

            // Update energy timer
            if (rightData.evConnectionStatus == 2) {
                energyTimerRight++;
            }

            // Generate session ID if not already generated
            if (right_session_id[0] == '\0' && rightData.evConnectionStatus == 2) {
                generate_uuid(right_session_id);
            }

            // Update last known SOC
            if (rightData.evConnectionStatus == 2) {
                lastRightSoc = (rightData.status >> 8) & 0xFF; // Assuming SOC is in the higher byte of status
            }
        
        StationStatus statusR = station_state_update(&rightData.evConnectionStatus, 1);


            // Reset right gun metrics if needed
            if(statusR.gun1_display == 1) {
                energyTansferedSoFarRight = 0;
                energyTimerRight = 0;
                lastEnergyUpdateTimeRight = 0;
                right_session_id[0] = '\0'; // Also reset session ID
            }

            int screenR = statusR.gun1_display;
            int charging_statusR = statusR.gun1_state;
            if(statusR.gun1_display == 3){
                charging_statusR = 5;
            }
            // printf("Right Gun Display: %d, Charging Status: %d\n", screenR, charging_statusR);

        
            //update the gun status
            // check_faults(&rightData, 1);

            // Create and publish vehicle status
            rightData.gun_index = 1;

            if(rightData.evConnectionStatus == 0){
                rightGunTracker.estimatedTime = 0;
                rightGunTracker.inProgress = false;
                rightGunTracker.isEstimatedDone = false;
                rightGunTracker.perPercentTime = 0;
            }
            
          

            if(rightData.evConnectionStatus == 4){
                screenR = 1;
            }

            if (atomic_load(&isRfidTapped)) {
                strncpy(rfidDataHex, current_id_tag, sizeof(rfidDataHex) - 1);
                rfidDataHex[sizeof(rfidDataHex) - 1] = '\0'; // Ensure null termination

            }

            if(rightData.evConnectionStatus == 0 || rightData.evConnectionStatus == 2 ||  rightData.evConnectionStatus == 3){
                // rfidDataHex should be empty
                memset(rfidDataHex, 0, sizeof(rfidDataHex));
            }
            

            cJSON* vehicle_doc = create_vehicle_status_json(&rightData, "yin", rightEnergy, energyTimerRight, lastRightSoc, lastRightVehicleId, lastRightDeltaEnergy, shouldReconnect, isRightGunFaulty, lastRightEnergy);
            if (vehicle_doc) {
                publish_json(vehicle_doc, TOPIC_RIGHT_VEHICLE);
                cJSON_Delete(vehicle_doc);
            }
                if(rightData.evConnectionStatus == 0){
                    reset_gun_data_after_disconnect(&rightData, 1);
                }
            
            
            // Create and publish heartbeat
            cJSON* hb_docR = create_heartbeat_json(&rightData, "yin", charging_statusR, screenR, 
                                                 energyTansferedSoFarRight, right_session_id, energyTimerRight, lastRightSoc, lastRightVehicleId, lastRightDeltaEnergy, rightChargingAvailable, estimatedTimeTOFullSocRight, lastRightEnergy
                                                 );
            if (hb_docR) {
                publish_json(hb_docR, TOPIC_RIGHT_HEARTBEAT);
                cJSON_Delete(hb_docR);
            }
        }
}

}

/* Subscribling the topics */
void mqtt_subscribe_to_topics(void) {
    char topic_right[100];


    snprintf(topic_right, sizeof(topic_right),
             "tetra/server/%" PRId32 "/send_command/yin", station_id);

    const char* topics[] = { topic_right };

    for (int i = 0; i < sizeof(topics)/sizeof(topics[0]); i++) {
        esp_mqtt_client_subscribe(client, topics[i], 1);
        ESP_LOGI(TAG, "Subscribed to %s", topics[i]);
    }

    uint8_t mac[6] = {0};  // 6-byte array for MAC address
    esp_err_t err = esp_wifi_get_mac(WIFI_IF_STA, mac);
    if (err == ESP_OK) {
        ESP_LOGI("MAC", "Wi-Fi STA MAC: %02X %02X %02X %02X %02X %02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        snprintf(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        ESP_LOGE("MAC", "Error reading MAC address: %d", err);
    }
}



void process_incoming_message(const char* topic, int topic_len, 
    const char* data, int data_len) {

        printf("Got something");

    if (strstr(topic, "send_command") != NULL) {
        
        char gun_id[10];  // Enough space for "yang", "yin", etc.

        char *last_slash = strrchr(topic, '/');
        if (last_slash != NULL) {
            strncpy(gun_id, last_slash + 1, sizeof(gun_id) - 1);
            gun_id[sizeof(gun_id) - 1] = '\0';  // Null-terminate to be safe
        }

        // ESP_LOGI(TAG, "Gun ID: %s", gun_id);

        // Parse JSON data
        cJSON *root = cJSON_ParseWithLength(data, data_len);
        if (root == NULL) {
            // ESP_LOGE(TAG, "Failed to parse JSON data");
            return;
        }

        // Get command from JSON
        cJSON *command_json = cJSON_GetObjectItem(root, "command");
        if (command_json == NULL) {
            cJSON_Delete(root);
            return;
        }

        const char *command = command_json->valuestring;
        if(strcmp(command, "stop_charging") == 0) {
            
                if (strncmp(gun_id, "yang", 3) == 0){
                    handle_mqtt_stop_command(2);
                } else if (strncmp(gun_id, "yin", 3) == 0) {
                    handle_mqtt_stop_command(1);
                }
            
        }

        if(strcmp(command, "start_charging") == 0) {
            
            if (strncmp(gun_id, "yang", 3) == 0){
                handle_mqtt_start_command(2);
            } else if (strncmp(gun_id, "yin", 3) == 0) {
                handle_mqtt_start_command(1);
            }
        
        }

        // ====== 🔥 Firmware update command ======
        if(strcmp(command, "firmware_update") == 0) {
            cJSON *url_json = cJSON_GetObjectItem(root, "fw_url");
            if(url_json && cJSON_IsString(url_json)) {
                // Copy the URL safely
                strncpy(gstate.fw_url, url_json->valuestring, sizeof(gstate.fw_url) - 1);
                gstate.fw_url[sizeof(gstate.fw_url) - 1] = '\0'; // Null terminate
        
                // Trigger firmware update
                gstate.fw_update_start = true;
        
                ESP_LOGI("MQTT", "Firmware update triggered.");
                ESP_LOGI("MQTT", "Firmware URL: %s", gstate.fw_url);
        
                // Print current firmware update status
                ESP_LOGI("MQTT", "fw_update_start: %d", gstate.fw_update_start);
                ESP_LOGI("MQTT", "fw_update_in_progress: %d", gstate.fw_update_in_progress);
        
                // Print info about previously parsed firmware blocks, if any
                ESP_LOGI("MQTT", "Total firmware blocks: %d", gstate.total_blocks);
                for (int i = 0; i < gstate.total_blocks; i++) {
                    ESP_LOGI("MQTT", "Block %d: size=%d, addr_words[0]=0x%04X, addr_words[1]=0x%04X",
                            i,
                            gstate.blocks[i].size,
                            gstate.blocks[i].addr_words[0],
                            gstate.blocks[i].addr_words[1]);
                    // Optionally print first 8 bytes of block data as hex
                    char hexbuf[3 * 8 + 1] = {0};
                    for (int b = 0; b < 8 && b < gstate.blocks[i].size * 2; b++) {
                        sprintf(&hexbuf[b * 3], "%02X ", gstate.blocks[i].data[b]);
                    }
                    ESP_LOGI("MQTT", "Block %d first 8 bytes: %s", i, hexbuf);
                    }
                } else {
                    ESP_LOGE("MQTT", "No 'fw_url' provided or 'fw_url' is not a string for firmware update");
                }
            }
        if (strcmp(command, "esp_update") == 0) {
            if (strcmp(command, "esp_update") == 0) {

            cJSON *url_json = cJSON_GetObjectItem(root, "esp_url");
            if (url_json && cJSON_IsString(url_json) && url_json->valuestring) {

                const char *url = url_json->valuestring;
                // ESP_LOGI(TAG, "ESP OTA URL: %s", url);

                esp_http_client_config_t http_cfg = {
                .url = url,
                .timeout_ms = 60000,
                .keep_alive_enable = true,
                .crt_bundle_attach = esp_crt_bundle_attach,
                .buffer_size = 4096,
                .buffer_size_tx = 2048,
                .disable_auto_redirect = false,
                .max_redirection_count = 5,
            };

                esp_https_ota_config_t ota_cfg = {
                    .http_config = &http_cfg,
                };

                // ESP_LOGI(TAG, "Starting ESP OTA...");

                esp_err_t ret = esp_https_ota(&ota_cfg);
                if (ret == ESP_OK) {
                    // ESP_LOGI(TAG, "✅ ESP OTA successful! Rebooting...");
                    esp_restart();
                } else {
                    // ESP_LOGE(TAG, "❌ ESP OTA failed: %s", esp_err_to_name(ret));
                }

            } else {
                // ESP_LOGE(TAG, "Invalid or missing 'esp_url' for ESP OTA");
            }
        }

        }

   

    if (strcmp(command, "vehicle_id_disconnected_ack") == 0) {
            memset(lastRightVehicleId, 0, sizeof(lastRightVehicleId));
            memset(storedRightVehicleId, 0, sizeof(storedRightVehicleId));
            idGeneratedRight = false;
            printf("Vehicle ID cleared after session end\n");
            rightVehicleIDZero = true;
            rightEnergyInitialize = false;
    }
    


    if(strcmp(command, "clear_gun_fault") == 0) {
            
        if (strcmp(gun_id, "yang") == 0){
            handle_fault_status_command(2);
        } else if (strcmp(gun_id, "yin") == 0) {
            handle_fault_status_command(1);
        }
    
    }

    if(strcmp(command, "clear_charger_fault") == 0) {
            handle_fault_status_command(3);
    }

    if(strcmp(command, "full_reset") == 0) {
        handle_fault_status_command(4);
    }

    if (strcmp(command, "update_group_id") == 0) {
        cJSON *gid = cJSON_GetObjectItem(root, "groupId");
        if (gid && cJSON_IsString(gid)) {
            int new_id = atoi(gid->valuestring);
            update_group_id(new_id);
        }
    }

    

    if (strcmp(command, "update_station_id") == 0) {
        cJSON *gid = cJSON_GetObjectItem(root, "new_station_id");
        if (gid && cJSON_IsString(gid)) {
            int new_id = atoi(gid->valuestring);
            update_station_id(new_id);
        }
    }

    if (strcmp(command, "update_wifi_cred") == 0) {
        cJSON *wifi_name_json = cJSON_GetObjectItem(root, "new_wifi_name");
        cJSON *wifi_pass_json = cJSON_GetObjectItem(root, "new_wifi_pass");
        
        if (wifi_name_json && wifi_pass_json && 
            cJSON_IsString(wifi_name_json) && cJSON_IsString(wifi_pass_json)) {
            const char *wifi_name = wifi_name_json->valuestring;
            const char *wifi_pass = wifi_pass_json->valuestring;
            update_wifi_cred(wifi_name, wifi_pass);
        }
    }

    
    if (strcmp(command, "update_location_id") == 0) {
        cJSON *gid = cJSON_GetObjectItem(root, "locationId");
        if (gid && cJSON_IsString(gid)) {
            int new_id = atoi(gid->valuestring);
            update_location_id(new_id);
        }
    }
    
        
        cJSON_Delete(root);
    }
}


void handle_mqtt_stop_command(int gun_id) {
    if(gun_id == 2) {
        atomic_store(&chargingStoppedReceivedLeft, false);
    } 
    if(gun_id == 1) {
        atomic_store(&chargingStoppedReceivedRight, false);
    }
}

void handle_mqtt_start_command(int gun_id) {

        atomic_store(&chargingStartReceivedRight, false);
    
}

void handle_fault_status_command(int gun_id) {
    if(gun_id == 1) {
        atomic_store(&verifyRightFault, false);
    } 
    if(gun_id == 2) {
        atomic_store(&verifyLeftFault, false);
    }
    if(gun_id == 3) {
        atomic_store(&verifyAllStationFault, false);
    }
    if(gun_id == 4) {
        atomic_store(&verifyGunsAndStationsFault, false);
    }
}


// Calculation energy
// double energyTransferEstimation(double *vol, double *curr) {
//     double temp = ((*vol)*(*curr)*40.f)/(1000.f*1000.0f*60.0f*60.0f);
//     energyTansferedSoFar = energyTansferedSoFar + temp;
//     return round(energyTansferedSoFar * 100) / 100.0;
// }

double energyTransferEstimation(double *vol, double *curr, int gun_side) {
    double temp = ((*vol)*(*curr)*40.f)/(1000.f*1000.0f*60.0f*60.0f); // kWh
    
 
        if (temp > 0) {
            uint64_t currentTime = esp_timer_get_time();
            if (currentTime - lastEnergyUpdateTimeRight >= 1000000) { 
                energyTimerRight++;
                lastEnergyUpdateTimeRight = currentTime;
            }
        } else {
            // Reset timer when energy stops increasing
            lastEnergyUpdateTimeRight = 0;
        }
        
        energyTansferedSoFarRight += temp;
        return round(energyTansferedSoFarRight * 100) / 100.0;
    
    
}


void generate_uuid(char *uuid) {
    const char *hex_chars = "0123456789abcdef";
    for (int i = 0; i < 36; i++) {
        if (i == 8 || i == 13 || i == 18 || i == 23) {
            uuid[i] = '-';
        } else {
            uuid[i] = hex_chars[esp_random() % 16];
        }
    }
    uuid[36] = '\0';
}




// 0 = Not available (in use for fast charging)
// 1 = Available for slow charging
// 2 = Not operative





static void reset_gun_data_after_disconnect(GunData* data, int gunId)
{
    (void)gunId; // unused in AC, keep to avoid warnings

    /* Reset EV connection tracking */
    lastRightEvConnection = 0;
    // lastRightVehicleId = "\0";

    /* Clear vehicle IDs (string-safe) */
    memset(data->vehicleId, 0, sizeof(data->vehicleId));
    memset(data->stored_vehicle_id, 0, sizeof(data->stored_vehicle_id));

    /* Reset measurements */
    data->phaseCVoltage = 0;
    data->phaseCCurrent = 0;
    idGeneratedRight = false;
    data->phaseCActivePower = 0;
    /* Optional AC cleanup */
    data->evConnectionStatus = 0;
}




// check if you are getting any faults
/*
void check_faults(GunData* data, int gunId) {
    if (data == NULL) {
        ESP_LOGE(TAG, "NULL GunData pointer provided");
        return;
    }

    bool rightFault = data->fault_raw_bytes[0];  // Byte 0: Right gun fault
    bool leftFault = data->fault_raw_bytes[1];   // Byte 1: Left gun fault
    bool stationFault = data->fault_raw_bytes[2] || data->fault_raw_bytes[3] ||
                        data->fault_raw_bytes[4] || data->fault_raw_bytes[5] ||
                        data->fault_raw_bytes[6] || data->fault_raw_bytes[7];  // Bytes 2-7: Station fault

    if (gunId == 1) {  // Right gun
        isRightGunFaulty = (rightFault || stationFault);  // Right gun or station fault
    } else if (gunId == 2) {  // Left gun
        isLeftGunFaulty = (leftFault || stationFault);   // Left gun or station fault
    } else {
        ESP_LOGE(TAG, "Invalid gun ID: %d", gunId);
    }
}

*/
void update_group_id(int32_t new_id) {
    if (save_config_value_to_flash("group_id", new_id) == ESP_OK) {
        group_id = new_id;
        ESP_LOGI(TAG, "Group ID = %" PRId32, group_id);
    }
}

void update_station_id(int32_t new_id) {
    if (save_config_value_to_flash("station_id", new_id) == ESP_OK) {
        build_mqtt_topics(station_id);
        mqtt_subscribe_to_topics();
        station_id = new_id;
        ESP_LOGI(TAG, "Station ID = %" PRId32, station_id);
        esp_restart(); // Restart to apply new station ID
    }
}

void update_wifi_cred(const char *new_name, const char *new_pass) {
    if (!new_name || !new_pass) return;
    
    // Directly copy to fixed buffers
    strncpy(wifi_name, new_name, sizeof(wifi_name) - 1);
    strncpy(wifi_pass, new_pass, sizeof(wifi_pass) - 1);
    
    // Ensure null-termination
    wifi_name[sizeof(wifi_name) - 1] = '\0';
    wifi_pass[sizeof(wifi_pass) - 1] = '\0';
    
    // Save to flash (if needed)
    save_string_to_flash("wifi_name", wifi_name);
    save_string_to_flash("wifi_pass", wifi_pass);
    wifi_init_sta();
}

void update_location_id(int32_t new_id) {
    if (save_config_value_to_flash("location_id", new_id) == ESP_OK) {
        location_id = new_id;
        // ESP_LOGI(TAG, "Location ID updated to %d", location_id);
    }
}


esp_err_t save_config_value_to_flash(const char *key, int32_t value) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open("storage", NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;

    err = nvs_set_i32(handle, key, value);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);
    return err;
}

esp_err_t save_string_to_flash(const char *key, const char *value) {
    if (key == NULL || value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open("storage", NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }


    err = nvs_set_str(handle, key, value);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);
    return err;
}


void generate_vehicle_id(char *buffer,
                         size_t buffer_len,
                         int stationId,
                         const char *gunId)
{
    if (!buffer || buffer_len < 32) {
        return;
    }

    uint32_t r = esp_random();

    int rand_digits = r % 1000;   // 000–999

    char a1 = random_alnum();
    char a2 = random_alnum();
    char a3 = random_alnum();

    snprintf(buffer, buffer_len,
             "%d-%03d-%s-%c%c%c",
             stationId,
             rand_digits,
             gunId,
             a1, a2, a3);
}

char random_alnum(void)
{
    const char charset[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
    return charset[esp_random() % (sizeof(charset) - 1)];
}
