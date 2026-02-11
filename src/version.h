    #ifndef VERSION_H
    #define VERSION_H

    // =============================================
    // IoT Firmware Version Information
    // =============================================

    // ------------------------------
    // Current Version (SemVer 2.0.0)
    // ------------------------------
    #define IOT_VERSION_MAJOR 1
    #define IOT_VERSION_MINOR 0
    #define IOT_VERSION_PATCH 0
    #define IOT_VERSION_STRING "1.3.4"

    // Version code for numeric comparisons (MMmmpppp)
    #define IOT_VERSION_CODE (IOT_VERSION_MAJOR * 1000000 + \
                            IOT_VERSION_MINOR * 10000 + \
                            IOT_VERSION_PATCH * 100)

    // Release type (ALPHA, BETA, RC, STABLE)
    #define IOT_RELEASE_TYPE "STABLE"

    // Build timestamp (automatically generated)
    #define IOT_BUILD_TIMESTAMP __DATE__ " " __TIME__


    // ------------------------------
    // Version Description
    // ------------------------------
    #define IOT_VERSION_DESCRIPTION "Initial stable release with core functionality"


    // ------------------------------
    // Compatibility Information
    // ------------------------------
    #define IOT_HW_COMPATIBILITY "\
    • Hardware Rev 2.0+\n\
    • ESP32-WROOM-32D\n\
    • CAN transceiver SN65HVD230\n\
    "
    #define IOT_SW_COMPATIBILITY "\
    • ESP-IDF 4.4+\n\
    • Arduino Core 2.0.5+\n\
    • MQTT Broker: Mosquitto 2.0+\n\
    "

    // ------------------------------
    // Version History (Changelog)
    // ------------------------------
    #define IOT_CHANGELOG "\
    [1.0.0] - 05-07-2025\n\
    • Initial stable release\n\
    • Feature complete for MVP\n\
    • Improved connection stability\n\
    \n\
    [0.3.1] - 19-05-2025\n\
    • Fixed: Reconnect interval calculation\n\
    • Fixed: MQTT payload formatting\n\
    • Optimized: CAN bus message handling\n\
    \n\
    [0.3.0] - 07-04-2025\n\
    • Fixed: CAN message\n\
    • Improved: MQTT topic structure\n\
    \n\
    [0.2.0] - 03-04-2025\n\
    • Added: Structure for keeping variables\n\
    \n\
    [0.1.0] - 26-03-2025\n\
    • Initial prototype\n\
    • Basic CAN communication\n\
    • MQTT publishing framework\n\
    "

    // ------------------------------
    // Version Metadata Macros
    // ------------------------------
   
    // ------------------------------
    // Helper Macros
    // ------------------------------
   

    #endif // VERSION_H