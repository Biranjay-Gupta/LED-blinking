#include "globals.h"
#include "can.h"
#include "firmware_update.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include "can_firmware_sync.h"
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define TAG "FW_UPDATE"
#include <string.h>
#include <stdbool.h>
#include "esp_crt_bundle.h"
#include "esp_partition.h"
#define CHUNK_SIZE 2048  // 2KB or adjust as needed
#define FIRMWARE_CHUNK_SIZE 4096
#define MAX_LINE_LENGTH 260
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_task_wdt.h"
#include "esp_system.h"

#define OTA_BUFFER_SIZE 4096  // Optimal chunk size for ESP32
// CAN IDs and Keys
#define BOOT_ID      0x12EF34AB
#define RESP_ID      0x12EF34AA
#define MAX_RETRIES  3
#define BLOCK_ACK_TIMEOUT_MS 5000
#define CAN_TEST_ID  0x123

#include "esp_system.h"


char *get_line_from_partition();
void reset_line_reader();


static char last_line[MAX_LINE_LENGTH] = {0};
static bool line_cached = false;

bool gotIbAck = false;
bool *ptrGotIbAck = &gotIbAck;

// In your header file (for shared state)
typedef struct {
    const esp_partition_t *partition;
    size_t offset;
    char buffer[CHUNK_SIZE];
    size_t buffer_len;
    size_t buffer_pos;
    int current_line_num;  // Tracks which line to return next
} LineReaderState;

// Initialize this once at startup
LineReaderState reader_state = {
    .partition = NULL,
    .offset = 0,
    .buffer_len = 0,
    .buffer_pos = 0,
    .current_line_num = 1  // Start at line 1
};

void reset_line_reader() {
    reader_state.offset = 0;
    reader_state.buffer_len = 0;
    reader_state.buffer_pos = 0;
    reader_state.current_line_num = 1;
}

typedef struct {
    const esp_partition_t *partition;
    size_t offset;
    char buffer[CHUNK_SIZE];
    size_t buffer_len;
    size_t buffer_pos;
    char leftover[MAX_LINE_LENGTH];
    size_t leftover_len;
} line_reader_t;

void line_reader_init(line_reader_t *reader, const esp_partition_t *partition);
bool wait_for_block_response(uint32_t expected_id, const uint8_t *expected_data, uint32_t timeout_ms);
void line_reader_init(line_reader_t *reader, const esp_partition_t *partition) {
    reader->partition = partition;
    reader->offset = 0;
    reader->buffer_len = 0;
    reader->buffer_pos = 0;
    reader->leftover_len = 0;
    memset(reader->buffer, 0, CHUNK_SIZE);
    memset(reader->leftover, 0, MAX_LINE_LENGTH);
}



static  uint8_t KEY[] = {0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A};    // Boot id (i have to send)
static  uint8_t RESPONSE_KEY[] = {0xA5, 0xA5, 0xA5, 0xA5, 0xA5, 0xA5, 0xA5, 0xA5}; // resp id (I will recive this)
static  uint8_t MCU_ACK_KEY[] = {0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55};

static esp_err_t http_event_handler(esp_http_client_event_t *evt) {
    return ESP_OK;
}
bool wait_for_can_response(uint32_t id, const uint8_t *expected_data, uint32_t timeout_ms);
esp_err_t can_send_for_bootloading(uint32_t identifier, uint8_t *data, uint8_t data_length);
esp_err_t can_send_for_bootloading_with_ack(uint32_t identifier, uint8_t *data, uint8_t data_length);
esp_err_t can_receive_message(uint32_t *id, uint8_t *data, TickType_t timeout_ticks);
void analyze_memory();

int count_lines_in_buffer(const char *buffer, int length);
char* get_line_from_buffer(const char *buffer, int pos);
void convert_can_frame_to_little_endian(uint8_t *can_frame);

static bool parse_hex_line(const char *line, uint8_t *bytes, int *byte_count) {
    if (line[0] != ':') return false;
    if (line != NULL) {
        // printf("Line: %s", line);
    } 
    int len = strlen(line);
    // printf("the line length is %d\n", len);
    if (len < 11) return false;
    
    *byte_count = (len - 1) / 2;
    // printf("the line lengtH  is %d AND BYTE_count IS %d\n", len, *byte_count);

    if (*byte_count > 256) return false;

    //TODO 
    for (int i = 0; i < *byte_count; i++) {
        if (sscanf(&line[1 + i*2], "%2hhx", &bytes[i]) != 1) {
            return false;
        }
    }
    
    // Verify checksum (two's complement)
    uint8_t checksum = 0;
    for (int i = 0; i < *byte_count; i++) {
        // printf("checksum is %d and bytes[%d] = %d \n", checksum, i, bytes[i]);

        checksum += bytes[i];
    }
    printf("\n");
    // printf("checksum is %d \n", checksum);
    // return checksum == 0;
    return true;
}

static bool download_and_parse_firmware() {
    if (strlen(gstate.fw_url) == 0) {
        ESP_LOGE(TAG, "No firmware URL provided");
        return false;
    }

    // ---------------- PARTITION ----------------------------------

    const esp_partition_t *partition = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "mydownload");
    
    if (!partition) {
        ESP_LOGE(TAG, "Partition 'storage' not found!");
        return false;
    }

    // Erase partition before writing
    esp_err_t perr = esp_partition_erase_range(partition, 0, partition->size);
    if (perr != ESP_OK) {
        ESP_LOGE(TAG, "Failed to erase partition: %s", esp_err_to_name(perr));
        return false;
    }
    ESP_LOGI(TAG, "Partition erased and ready.");

    bool is_https = strncmp(gstate.fw_url, "https://", 8) == 0;

    
    
    esp_http_client_config_t config = {
        .url = gstate.fw_url,
        .event_handler = http_event_handler,
        .timeout_ms = 60000,          // Increased timeout
        .buffer_size = 16384,         // Larger receive buffer
        .buffer_size_tx = 1024,       // Larger transmit buffer
        .transport_type = is_https ? HTTP_TRANSPORT_OVER_SSL : HTTP_TRANSPORT_OVER_TCP,
        .skip_cert_common_name_check = is_https,
        .crt_bundle_attach = is_https ? esp_crt_bundle_attach : NULL,
        .disable_auto_redirect = false,
        .max_redirection_count = 5     // Handle redirects
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "Failed to initialize HTTP client");
        return false;
    }

    // Set headers
    esp_http_client_set_header(client, "Accept-Encoding", "identity");
    esp_http_client_set_header(client, "Cache-Control", "no-cache");

    // First perform HEAD request to check file
    esp_http_client_set_method(client, HTTP_METHOD_HEAD);
    esp_err_t err = esp_http_client_perform(client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "HEAD request failed: %s", esp_err_to_name(err));
        esp_http_client_cleanup(client);
        return false;
    }

    int status = esp_http_client_get_status_code(client);
    int content_length = esp_http_client_get_content_length(client);
    ESP_LOGI(TAG, "HTTP Status: %d, Content-Length: %d", status, content_length);

    if (status != 200 || content_length <= 0) {
        ESP_LOGE(TAG, "Invalid status or content length");
        esp_http_client_cleanup(client);
        return false;
    }

    // Now perform GET request
    esp_http_client_set_method(client, HTTP_METHOD_GET);
    err = esp_http_client_open(client, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GET request failed: %s", esp_err_to_name(err));
        esp_http_client_cleanup(client);
        return false;
    }

    // ESP_LOGI(TAG, "Free heap: %d", esp_get_free_heap_size());

    ESP_LOGI("MEMORY", "Free heap: %" PRIu32 " bytes", (uint32_t)esp_get_free_heap_size());
    analyze_memory();
    // Additional memory info
    ESP_LOGI("MEMORY", "Minimum free heap: %" PRIu32 " bytes", 
            (uint32_t)esp_get_minimum_free_heap_size());
    
    // For smaller values you can use:
    ESP_LOGI("MEMORY", "Current task watermark: %d bytes", 
            uxTaskGetStackHighWaterMark(NULL));
    

    

// ===================================================================================================================================================================






            

            uint8_t *chunk_buffer = malloc(CHUNK_SIZE);
            if (!chunk_buffer) {
                ESP_LOGE(TAG, "Failed to allocate chunk buffer");
                esp_http_client_cleanup(client);
                return false;
            }

            int total_read = 0;
            int partition_offset = 0;

            while (1) {
                int read_len = esp_http_client_read(client, (char*)chunk_buffer, CHUNK_SIZE);
                if (read_len < 0) {
                    ESP_LOGE(TAG, "Error reading data");
                    free(chunk_buffer);
                    esp_http_client_cleanup(client);
                    return false;
                } else if (read_len == 0) {
                    // Finished
                    break;
                }

                esp_err_t perr = esp_partition_write(partition, partition_offset, chunk_buffer, read_len);
                if (perr != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to write chunk to partition: %s", esp_err_to_name(perr));
                    free(chunk_buffer);
                    esp_http_client_cleanup(client);
                    return false;
                }

                partition_offset += read_len;
                total_read += read_len;

                ESP_LOGI(TAG, "Written %d bytes to partition (Total downloaded: %d)", read_len, total_read);
                vTaskDelay(1); 
            }

            // free(chunk_buffer);
            // esp_http_client_close(client);
            // esp_http_client_cleanup(client);

            ESP_LOGI(TAG, "✅ Firmware downloaded and written to partition (%d bytes)", total_read);

    ESP_LOGI(TAG, "=== Starting firmware update ===");

    // [1] Send unlock key with retries
    // ESP_LOGI(TAG, "Sending unlock key...");
    // for (int i = 0; i < 3; i++) {
    //     if (can_send_message_for_bootloading(BOOT_ID, KEY, 8) == ESP_OK) {
    //         break;
    //     }
    //     vTaskDelay(pdMS_TO_TICKS(100));
    // }

        can_send_message_for_bootloading(BOOT_ID, KEY, 8);

    // ===================== Waiting for first some acks ==========================

    ESP_LOGI(TAG, "Waiting for enter  to application mode...");

    printf("MCU is in Applicaiton \n");
    
    ESP_LOGI(TAG, "Waiting for enter  to bootloader mode...");
    uint8_t boot_mode_data[8] = {4, 0, 0, 0, 0, 0, 0, 0};
    if (!wait_for_can_response(RESP_ID, boot_mode_data, 20000)) {
        ESP_LOGE(TAG, "MCU did not enter bootloader mode \n");
       
        // i have to send last two messages for pooping out from boot loader and jump to application layer
        
        esp_http_client_cleanup(client);
        return false;
    }

    printf("MCU is in boot loader \n");
    



    // [2] Wait for unlock response
    ESP_LOGI(TAG, "Waiting for device response...");
    if (!wait_for_can_response(RESP_ID, RESPONSE_KEY, 15000)) {
        ESP_LOGE(TAG, "No valid response from device");
    }


    // Parse HEX lines
    int pos = 0;
    int block = 0;
    uint32_t total_number_of_bytes = 0;
    // line_reader_t reader;
    line_reader_t reader;  // Declare the struct
    line_reader_init(&reader, partition);  // Initialize it
    // char *line = get_line_from_partition(&reader);

    while (total_number_of_bytes < content_length) {
        esp_task_wdt_reset();  // Feed the watchdog
        vTaskDelay(pdMS_TO_TICKS(1));  // Yield to other tasks
        uint8_t bytes[256];
        // char *line = get_line_from_buffer(buffer, pos);
        printf("Wait getting first line\n");
        // First line
    char *line = get_line_from_partition(&reader);
    if (line) {
        // printf("1st line: %s\n", line);
        
    } else {
        printf("No more lines or error\n");
    }

    char *working_line = strdup(line);

    if (!working_line) {
        ESP_LOGE(TAG, "Memory allocation failed");
        return false;
    }

    // Store copy for potential re-use (safely)
    strncpy(last_line, working_line, MAX_LINE_LENGTH-1);
    last_line[MAX_LINE_LENGTH-1] = '\0'; // Ensure null-termination
    line_cached = true;

    


        if (line != NULL) {
            printf("%s\n", line);  // Safely prints the line (no format vulnerability)
            
            if(line[0] != ':') {  // Fixed: Check first character of line
                free(line);
                pos++;
                continue;
            }
            // ✅ Check if line[5] to line[11] are all '0'
            bool all_zero = true;
            for (int i = 7; i <= 12; i++) {
                if (line[i] != '0') {
                    all_zero = false;
                    break;
                }
            }

            if (all_zero) {
                printf("Characters 6 to 12 are all zero — skipping\n");
                free(line);
                can_send_for_bootloading(BOOT_ID, RESPONSE_KEY, 8);
                can_send_for_bootloading(BOOT_ID, RESPONSE_KEY, 8);

                return true;
            }
            
            int byte_count;
            if (parse_hex_line(line, bytes, &byte_count)) {

                // int length = bytes[0];
                // int rtype = bytes[3];
                uint8_t *data = &bytes[4];
                printf("\n\n");

                if (pos == 0) {
                    // Parse 32-bit value (little-endian like Python)
                    block++;
                    uint32_t temp = data[18] | (data[19] << 8) | 
                                   (data[20] << 16) | (data[21] << 24);
                    gstate.entry_point = ((temp & 0xFFFF) << 16) | ((temp >> 16) & 0xFFFF);
                    
                    uint8_t first_frame[8] = {
                        data[22], data[23], data[24],  
                        data[25], data[26], data[27],  
                        0xFF, 0xFF          
                    };

                    convert_can_frame_to_little_endian(first_frame);

                    can_send_for_bootloading(BOOT_ID, first_frame, 8);
                    // wait_for_can_response(RESP_ID, MCU_ACK_KEY, 20000);
                    printf("\n");
                    uint8_t second_frame[8] = {
                                data[28], data[29], data[30],  
                                data[31], 0xFF, 0xFF,  
                                0xFF, 0xFF    
                            };
                    convert_can_frame_to_little_endian(second_frame);

                    // printf("Data CAN: ");
                    //     for (int k = 0; k < 8; k++) {
                    //         printf("%02X ", second_frame[k]);
                    //     }
                    // can_send_for_bootloading(BOOT_ID, second_frame, 8);
                    can_send_for_bootloading_with_ack(BOOT_ID, second_frame, 8);
                    printf("\n");
                    

                    free(line);
                    pos++;
                    continue;
                }
                
                
                // from pos 1 starts here =========================================================
                uint16_t size_words = (data[1] << 8) | data[0];  // Little-endian
                
                size_t total_bytes = size_words * 2;
                printf("Block size is: %d and block count is: %d", total_bytes, block);

                
                block++;
                if(block > 1){
                    if (!wait_for_can_response(RESP_ID, MCU_ACK_KEY, 20000)) {
                        ESP_LOGE(TAG, "No valid response from device in between blocks");
                        
                         
                        // i have to send last two messages for pooping out from boot loader and jump to application layer
                        
                        esp_http_client_cleanup(client);
                        return false;
                    }
                }
                vTaskDelay(pdMS_TO_TICKS(2000));  // Blocking delay (10 ms)
                uint8_t can_frame[8] = {};
                size_t bytes_processed = 0;
                uint16_t can_frame_number = 0;
                // int sent_frame_count = 0;;
                // Special first frame processing
                if (total_bytes >= 6) {
                    uint8_t first_frame[8] = {
                        data[0], data[1], data[2],   // C2 63 08
                        data[3], data[4], data[5],   // 00 04 50
                        0xFF, 0xFF                   // Padding
                    };
                    
                    // uint32_t can_id = (word1 << 16) | word0;
                    convert_can_frame_to_little_endian(first_frame);
                    // printf("Data CAN: ");
                    //                 for (int k = 0; k < 8; k++) {
                    //                     printf("%02X ", first_frame[k]);
                    //                 }
                                    can_send_for_bootloading(BOOT_ID, first_frame, 8);
                    bytes_processed = 6;
                    can_frame_number++;
                }

                bool first_line_of_block = true;

                // Unified processing loop for remaining data
                while (bytes_processed < total_bytes) {
                    
                    char *next_line = NULL;

                    if (first_line_of_block) {
                        next_line = working_line;  // put working_line in next_line if it is first block
                        first_line_of_block = false;
                    }else{
                        char *next_line = get_line_from_partition(&reader);
                    }

                    if(next_line == NULL ) {
                        
                            ESP_LOGE(TAG, "No more lines available and no cached line");
                            
                    }
                    
                    if (next_line != NULL) {
                        // printf("Line: %s", next_line);
                    } 

                    if (!next_line) {
                        ESP_LOGE(TAG, "Unexpected EOF");
                        return false;
                    }

                    uint8_t rec[256];
                    int rec_len;
                    if (!parse_hex_line(next_line, rec, &rec_len)) {
                        free(next_line);
                        //free(buffer);
                        // buffer = NULL;
                         
                        // i have to send last two messages for pooping out from boot loader and jump to application layer
                        
                        esp_http_client_cleanup(client);
                        return false;
                    }



                    // Calculate where to start in this line's data
                    uint8_t *line_data = rec + 4;
                    size_t line_bytes = bytes[0];
                    bool done = false;
                    
                    for (int i = 0; i < total_bytes;) {
                        for (int j = 0; j < line_bytes; j += 8) { 
                            if (bytes_processed == 6 && j < 6) {
                                j = 6;  
                            }

                    
                            int remaining_bytes = line_bytes - j;
                            int bytes_to_copy = (remaining_bytes >= 8) ? 8 : remaining_bytes;
                    
                            // memset(can_frame, 0, 8);  // Clear frame
                            memset(can_frame, 0xFF, 8);  // Sets all 8 bytes to 0xFF

                    
                            if (remaining_bytes < 8) {
                                // printf("Partial frame at end of line - remaining_bytes=%d\n", remaining_bytes);
                                
                                // Copy remaining bytes from current line
                                memcpy(can_frame, &line_data[j], bytes_to_copy);
                                bytes_processed += bytes_to_copy;
                                // printf("Byte count is %d \n", bytes_processed);


                                if(bytes_processed >= total_bytes + 6){
                                    convert_can_frame_to_little_endian(can_frame);
                                    // printf("Data CAN: ");
                                    // for (int k = 0; k < 8; k++) {
                                    //     printf("%02X ", can_frame[k]);
                                    // }
                                    printf("\nDone for this BLock Going to next block and the next block will be %d\n", block+1);
                                    // can_send_for_bootloading(BOOT_ID, can_frame, 8);
                                    can_send_for_bootloading_with_ack(BOOT_ID, can_frame, 8);
                                    done = true;
                                    break;   // i am talking about this break
                                }

                                // Get next line if available
                                char *line = get_line_from_partition(&reader);
                                if (line && parse_hex_line(line, bytes, &byte_count)) {
                                    uint8_t *next_line_data = &bytes[4];
                                    free(line);
                                    int bytes_needed = 8 - bytes_to_copy;

                                    // printf("Bytes Needed: %d\n", bytes_needed);
                    
                                    // Fill rest of frame from next line
                                    memcpy(&can_frame[bytes_to_copy], next_line_data, bytes_needed);
                                    bytes_processed += bytes_needed;  
                                    // printf("Byte count is %d \n", bytes_processed);

                    
                                    // Update state for next iteration
                                    pos++;
                                    line_data = next_line_data;
                                    line_bytes = bytes[0];  // Update with new line's length
                                    j = -8 + bytes_needed; // Adjust j (-8 because loop will add 8)
                                }
                            } else {
                                // Normal case: copy full 8-byte chunk
                                memcpy(can_frame, &line_data[j], 8);
                                bytes_processed += 8;
                            }
                            convert_can_frame_to_little_endian(can_frame);
                            // Print CAN frame
                            // printf("Data CAN: ");
                            // for (int k = 0; k < 8; k++) {
                            //     printf("%02X ", can_frame[k]);
                            // }

                            // can_send_for_bootloading(BOOT_ID, can_frame, 8);
                            can_send_for_bootloading_with_ack(BOOT_ID, can_frame, 8);

                            if(bytes_processed >= total_bytes + 6){
                                printf("\nDone for this BLock Going to next block and the next block will be %d\n", block+1);
                                done = true;
                                break;   // i am talking about this break
                            }

                            // printf(" send frame: %d", ++sent_frame_count);
                            // printf("\n");
                    
                            // Update total bytes processed
                            i += bytes_to_copy;
                            // printf(" Free Heap: %" PRIu32, esp_get_free_heap_size());
                        }
                        // pos++;  // Move to next line after processing current one
                        if(done){
                            break;
                        }
                    }
                    free(next_line);
                    break;
                }
                
            }
            
            free(line);
        } else {
            printf("Line %d not found.\n", pos);
            return false;
        }
        pos++;
    }

    //free(buffer);
    // buffer = NULL;
    printf("Total block is parsed and the block number is %d", block);
    // i have to send last two messages for pooping out from boot loader and jump to application layer
    
    esp_http_client_cleanup(client);
    
    return block > 0;
}

bool wait_for_can_response(uint32_t expected_id, const uint8_t *expected_data, uint32_t timeout_ms) {
    uint32_t start_time = xTaskGetTickCount();
    uint32_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    
    while ((xTaskGetTickCount() - start_time) < timeout_ticks) {
        uint32_t received_id;
        uint8_t received_data[8] = {0};
        
        // Try to receive a message with a short timeout to avoid blocking too long
        esp_err_t ret = can_receive_message(&received_id, received_data, pdMS_TO_TICKS(100));
        
        if (ret == ESP_OK) {
            // Print what we received
            ESP_LOGI(TAG, "Received CAN message - ID: 0x%08X, Data: %02X %02X %02X %02X %02X %02X %02X %02X",
                (unsigned int)received_id,
                received_data[0], received_data[1], received_data[2], received_data[3],
                received_data[4], received_data[5], received_data[6], received_data[7]);
       
            
            // Check if this is the message we're waiting for
            if (received_id == expected_id) {
                if (expected_data == NULL) {
                    // If no specific data expected, just matching ID is enough
                    return true;
                } else {
                    // Compare the received data with expected data
                    if (memcmp(received_data, expected_data, 8) == 0) {
                        ESP_LOGI(TAG, "Got expected response on ID 0x%08X", (unsigned int)expected_id);
                        return true;
                    } else {
                        ESP_LOGW(TAG, "ID matched but data didn't match expected response");
                    }
                }
            }
        } else if (ret != ESP_ERR_TIMEOUT) {
            // Handle other errors (not timeout)
            ESP_LOGE(TAG, "CAN receive error: %s", esp_err_to_name(ret));
            return false;
        }
        // If ret == ESP_ERR_TIMEOUT, just continue the loop
    }
    
    ESP_LOGE(TAG, "Timeout waiting for CAN response on ID 0x%08X", (unsigned int)expected_id);
    esp_restart();
    return false;
}


bool wait_for_block_response(uint32_t expected_id, const uint8_t *expected_data, uint32_t timeout_ms) {
    uint32_t received_id;
    uint8_t received_data[8];

    TickType_t start_tick = xTaskGetTickCount();
    TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);

    while ((xTaskGetTickCount() - start_tick) < timeout_ticks) {
        if (can_receive_message(&received_id, received_data, pdMS_TO_TICKS(100)) == ESP_OK) {
            if (received_id == expected_id && memcmp(received_data, expected_data, 8) == 0) {
                return true; // Expected frame received
            }
        }
    }


    esp_restart();
}








void firmware_update()
{
    gstate.fw_update_in_progress = true;
    gstate.can_normal_processing = false;  // Disable normal handling
    // [3] Download and parse firmware
    ESP_LOGI(TAG, "Downloading firmware...");
    if (!download_and_parse_firmware()) {
        ESP_LOGE(TAG, "Firmware download/parse failed");
        esp_restart();
        goto update_failed;
    }


    printf("\n\n\nGot the response... \n\n");

    
    
    

    ESP_LOGI(TAG, "=== Firmware update successful ===");
    
    esp_restart();


update_failed:
    gstate.fw_update_start = false;
    gstate.fw_update_in_progress = false;
    gstate.can_normal_processing = true;
}


// Also need to fix the can_receive_message function signature
esp_err_t can_receive_message(uint32_t *id, uint8_t *data, TickType_t timeout_ticks) {
    twai_message_t msg;
    esp_err_t ret = twai_receive(&msg, timeout_ticks);
    
    if (ret == ESP_OK) {
        *id = msg.identifier;
        memcpy(data, msg.data, msg.data_length_code);
        return ESP_OK;
    } else if (ret == ESP_ERR_TIMEOUT) {
        ESP_LOGD(TAG, "CAN receive timeout");
        return ESP_ERR_TIMEOUT;
    } else {
        ESP_LOGE(TAG, "CAN receive error: %s", esp_err_to_name(ret));
        return ret;
    }
}

int count_lines_in_buffer(const char *buffer, int length) {
    int lines = 0;
    for (int i = 0; i < length; i++) {
        if (buffer[i] == '\n') {
            lines++;
        }
    }
    // If the last line doesn't end with '\n', count it too
    if (length > 0 && buffer[length-1] != '\n') {
        lines++;
    }
    return lines;
}


void convert_can_frame_to_little_endian(uint8_t *can_frame) {
    // Swap bytes for 16-bit values (every 2 bytes)
    for (int i = 0; i < 8; i += 2) {
        uint8_t temp = can_frame[i];
        can_frame[i] = can_frame[i + 1];
        can_frame[i + 1] = temp;
    }
}

esp_err_t can_send_for_bootloading(uint32_t identifier, uint8_t *data, uint8_t data_length) {

    can_send_message_for_bootloading(identifier, data, data_length);
    // vTaskDelay(15); 
    return true;
    // wait for 555555.................
}

uint8_t IB_mode_data[8] = {0, 0, 0, 0, 0, 0, 0, 0};

esp_err_t can_send_for_bootloading_with_ack(uint32_t identifier, uint8_t *data, uint8_t data_length) {
    can_send_message_for_bootloading(identifier, data, data_length);
    bool gotAck = wait_for_block_response(RESP_ID, IB_mode_data, 60000);
    return gotAck;
    
}



void analyze_memory() {
    // Basic heap information
    printf("\n===== MEMORY ANALYSIS =====\n");
    printf("Current free heap: %u bytes\n", (unsigned int)esp_get_free_heap_size());
    printf("Minimum ever free heap: %u bytes\n", (unsigned int)esp_get_minimum_free_heap_size());
    
    // Detailed heap capabilities
    printf("\n[Heap Capabilities]\n");
    printf("8-bit accessible DRAM: %u bytes\n", heap_caps_get_free_size(MALLOC_CAP_8BIT));
    printf("32-bit accessible DRAM: %u bytes\n", heap_caps_get_free_size(MALLOC_CAP_32BIT));
    printf("DMA capable memory: %u bytes\n", heap_caps_get_free_size(MALLOC_CAP_DMA));
    printf("SPI RAM (if available): %u bytes\n", heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    
    // Fragmentation analysis
    multi_heap_info_t info;
    heap_caps_get_info(&info, MALLOC_CAP_8BIT);
    printf("\n[Fragmentation Analysis]\n");
    printf("Total free bytes: %u\n", info.total_free_bytes);
    printf("Largest free block: %u\n", info.largest_free_block);
    printf("Allocated blocks: %u\n", info.allocated_blocks);
    printf("Free blocks: %u\n", info.free_blocks);
    printf("Estimated fragmentation: %.1f%%\n", 
          100.0 - (info.largest_free_block * 100.0 / info.total_free_bytes));
    
    // Task memory usage
    printf("\n[Task Stack Usage]\n");
    TaskHandle_t current_task = xTaskGetCurrentTaskHandle();
    printf("Current task '%s' high watermark: %u bytes\n", 
           pcTaskGetName(current_task), 
           uxTaskGetStackHighWaterMark(current_task));
    
    // Optional: Detailed heap dump (comment out if not needed)
    printf("\n[Detailed Heap Info]\n");
    heap_caps_print_heap_info(MALLOC_CAP_8BIT);
}


#define HEX_LINE_PREFIX   ':'
#define MAX_HEX_LINE_LEN  512  // Adjust as needed


  

char *get_line_from_partition() {
    // Initialize partition on first call
    if (!reader_state.partition) {
        reader_state.partition = esp_partition_find_first(
            ESP_PARTITION_TYPE_DATA, 
            ESP_PARTITION_SUBTYPE_ANY, 
            "mydownload");
        if (!reader_state.partition) {
            ESP_LOGE("HEX_READER", "Partition not found");
            return NULL;
        }
    }

    char line[MAX_HEX_LINE_LEN];
    size_t line_pos = 0;
    int target_line = reader_state.current_line_num;

    while (1) {
        // Refill buffer if empty
        if (reader_state.buffer_pos >= reader_state.buffer_len) {
            if (reader_state.offset >= reader_state.partition->size) {
                return NULL;  // EOF
            }

            size_t to_read = MIN(CHUNK_SIZE, 
                               reader_state.partition->size - reader_state.offset);
            esp_err_t err = esp_partition_read(reader_state.partition, 
                                             reader_state.offset, 
                                             reader_state.buffer, 
                                             to_read);
            if (err != ESP_OK) {
                ESP_LOGE("HEX_READER", "Read error at 0x%x", reader_state.offset);
                return NULL;
            }
            reader_state.buffer_len = to_read;
            reader_state.buffer_pos = 0;
            reader_state.offset += to_read;
        }

        // Process buffer
        for (; reader_state.buffer_pos < reader_state.buffer_len; reader_state.buffer_pos++) {
            char c = reader_state.buffer[reader_state.buffer_pos];

            if (c == '\n' || c == ':') {
                // Found line end
                if (line_pos > 0 && line[0] == ':') {
                    line[line_pos] = '\0';
                    int current_line = reader_state.current_line_num++;
                    
                    if (current_line == target_line) {
                        return strdup(line);
                    }
                }
                
                // Reset for next line
                line_pos = 0;
                if (c == ':') {
                    line[line_pos++] = c;  // Start new line
                }
                continue;
            }

            if (line_pos < MAX_HEX_LINE_LEN - 1) {
                line[line_pos++] = c;
            }
        }
    }
}
