#ifndef CAN_H
#define CAN_H

#include "driver/gpio.h"
#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <stdint.h>
#include <stdbool.h>

void can_app_start(void);

#define MAX_CAN_SLOTS 63
#define MAX_DATA_LENGTH 8

typedef struct {
    uint32_t can_id;
    uint8_t data[8];
} CanSlot;

#define EV_DISCONNECTED 0
#define EV_CONNECTED    1
#define EV_CHARGING     2
#define EV_POST_CHARGE  3
#define ERROR       4


typedef struct {
    uint32_t objID;     // Message object index (1..n)
    uint32_t id;        // CAN message ID
    uint8_t  length;    // Length of data (0-8 bytes)
    uint8_t  data[8];   // Data field (maximum 8 bytes for standard CAN)
} CAN_Message;

// Enumeration for message identifiers
typedef enum {
    vSECC_CMS_301 = 0x301,
    CMSTOIOT_617 = 0x617,
    CMSTOIOT_61D = 0x61D,
    CMSTOIOT_603 = 0x603,
    CMSTOIOT_604 = 0x604,
    CMSTOIOT_605 = 0x605,
    //add  606, 607, 608, 609
    CMSTOIOT_606 = 0x606,
    CMSTOIOT_607 = 0x607,
    CMSTOIOT_608 = 0x608,
    CMSTOIOT_609 = 0x609,

} CAN_MessageID;

typedef enum {
    obj_vSECC_CMS_301 = 1,
    obj_vSECC_CMS_30A = 2, 
    obj_CMSTOIOT_617 = 3,
    obj_CMSTOIOT_61D = 4,
    obj_CMSTOIOT_60A = 5,
    obj_CMSTOIOT_603 = 6,
    obj_CMSTOIOT_604 = 7,
    obj_CMSTOIOT_605 = 8,
    obj_CMSTOIOT_606 = 9,
    obj_CMSTOIOT_607 = 10,
    obj_CMSTOIOT_608 = 11,
    obj_CMSTOIOT_609 = 12,

} CAN_objID;

typedef union {
    uint8_t raw_bytes[8];  // Access entire 8-byte CAN message
    
    struct {
        // Byte 0: Right Gun Faults (bits 0-7)
        uint8_t RightGunFault : 1;
        uint8_t RightPositiveContactorFault : 1;
        uint8_t RightNegativeContactorFault : 1;
        uint8_t RightGunIMDFault : 1;
        uint8_t RightIMDResFault : 1;
        uint8_t RightTempFault : 1;
        uint8_t RightParmanantFault : 1;
        // uint8_t RightUnusedBit7 : 1;  
        uint8_t LeftGunFault : 1;

        // Byte 1: Left Gun Faults (bits 8-15)
        uint8_t LeftPositiveContactorFault : 1;
        uint8_t LeftNegativeContactorFault : 1;
        uint8_t LeftGunIMDFault : 1;
        uint8_t LeftIMDResFault : 1;
        uint8_t LeftTempFault : 1;
        uint8_t LeftParmanantFault : 1;
        uint8_t ChargerFault : 1;
        // uint8_t LeftUnusedBit15 : 1;  // Padding

        // Byte 2: Charger Faults (bits 16-23)
        uint8_t ChargerPermantFault : 1;
        uint8_t ChargerTempFault : 1;
        uint8_t VoltageBalanceFault : 1;
        uint8_t CurrentBalanceFault : 1;
        uint8_t VoltageLimitFault : 1;
        uint8_t CurrentLimitFault : 1;
        uint8_t FrequncyLimitFault : 1;

        // Byte 3: More Charger Faults (bits 24-31)
        uint8_t EMButtonFault : 1;
        uint8_t SPDFault : 1;
        uint8_t ELRFBFault : 1;
        uint8_t ACContactorFault : 1;
        uint8_t ACEMFault : 1;
        uint8_t DCEM1Fault : 1;
        uint8_t DCEM2Fault : 1;
        uint8_t IMDM1Fault : 1;

        // Byte 4: ModBus/VSECC Faults (bits 32-39)
        uint8_t IMDM2Fault : 1;
        uint8_t VSECCCyclic : 1;
        uint8_t TonheRightCyclic : 1;
        uint8_t TonheLeftCyclic : 1;
        uint8_t TonheRight1Fault : 1;
        uint8_t TonheRight2Fault : 1;
        uint8_t TonheRight3Fault : 1;
        uint8_t TonheLeft1Fault : 1;

        // Byte 5: Tonhe Faults (bits 40-47)
        uint8_t TonheLeft2Fault : 1;
        uint8_t TonheLeft3Fault : 1;
        uint8_t RsvdBit42 : 1;
        uint8_t RsvdBit43 : 1;
        uint8_t RsvdBit44 : 1;
        uint8_t RsvdBit45 : 1;
        uint8_t RsvdBit46 : 1;
        uint8_t RsvdBit47 : 1;

        // Bytes 6-7: Reserved (bits 48-63)
        uint16_t rsvd1;
    } bitfaults;
} Charger_Left_Right_fault;

// Structure to hold all gun data
typedef struct {

    uint8_t gun_index;
    // Signals from 0x301 and 0x701
    bool        targetContactorStatus;
    uint8_t     evConnectionStatus;

    // Signals from 0x303 and 0x703
    double    measuredVoltage;
    double    measuredCurrent;
    double    totalMeasuredVoltageR;
    double    totalMeasuredCurrentR;
    double    totalMeasuredVoltageL;
    double    totalMeasuredCurrentL;
    uint16_t    status;

    uint8_t     stopCharging_ack;
    bool isChargingDone;

    char vehicleId[32];          // current vehicle id
    char stored_vehicle_id[32];  // last known vehicle id

    double      measuredDeltaEnergy;
    double      diffEnergyFromCAN;

    uint8_t fault_raw_bytes[8];      // Raw binary data
    char fault_hex_string[17];
    Charger_Left_Right_fault faultData;

    CanSlot slots[MAX_CAN_SLOTS];

    /* ===================== NEW FIELDS (DO NOT BREAK OLD ONES) ===================== */

    /* ---- 0x301 (Vehicle Status - extended) ---- */
    bool     stopcharger;          // stop charger command from firmware
    float    cpLineVoltage;        // CP line voltage
    uint16_t cpLineDuty;           // CP PWM duty

    /* ---- 0x603 (Phase Voltages) ---- */
    double phaseAVoltage;
    double phaseBVoltage;
    double phaseCVoltage;

    /* ---- 0x604 (Phase Currents) ---- */
    double phaseACurrent;
    double phaseBCurrent;
    double phaseCCurrent;

    /* ---- 0x605 (Phase Energies) ---- */
    double phaseAEnergy;
    double phaseBEnergy;
    double phaseCEnergy;

    /* ---- 0x606 (Active Power + Frequency) ---- */
    double phaseAActivePower;
    double phaseBActivePower;
    double phaseCActivePower;
    double frequency;

    /* ---- 0x617 (AC Faults - decoded bits) ---- */
    bool faultVoltage;
    bool faultCurrent;
    bool faultFrequency;
    bool faultNoPower;

    uint16_t targetContactorsStatus;
} GunData;


typedef enum {
    ENERGY_PROCESS_SUCCESS = 0,
    ENERGY_PROCESS_NULL_PTR,
    ENERGY_PROCESS_INVALID_SIDE,
    ENERGY_PROCESS_INVALID_DATA_LENGTH,
    ENERGY_PROCESS_ENERGY_OVERFLOW,
    ENERGY_PROCESS_NEGATIVE_DELTA
} EnergyProcessResult;



// CAN function prototypes
void can_receive_task(void *pvParameters);
void process_vSECC_CMS_301(GunData* gun, CAN_Message* msg);
void process_CMSTOIOT_61D(GunData* gun, CAN_Message* msg, uint8_t gun_side);
void check_can_availability();

void store_can_data(GunData* gun, uint32_t can_id, uint8_t* data);
void process_CMSTOIOT_617(GunData* gun, CAN_Message* msg);
void set_gun_slot(GunData* gun, int index, uint32_t can_id, uint8_t* data);
void set_charger_tx_data(GunData* gun, uint32_t can_id, uint8_t* data);
int get_can_index(uint32_t can_id);
esp_err_t can_send_message_for_bootloading(uint32_t identifier, uint8_t *data, uint8_t data_length);
void process_CAN_604_Current(GunData* gun, CAN_Message* msg);
void process_CAN_605_Energy(GunData* gun, CAN_Message* msg);
void process_CAN_606_PowerFreq(GunData* gun, CAN_Message* msg);
void process_CAN_603_Voltage(GunData* gun, CAN_Message* msg);
void can_recover_bus();

void firmware_update();
#endif // CAN_H