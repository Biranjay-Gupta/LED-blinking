/**
 * @file ws2812b.h
 * @brief WS2812B LED Strip Driver Header (FreeRTOS Task Based)
 */

#ifndef WS2812B_H
#define WS2812B_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "esp_err.h"

/* ================================
   CONFIGURATION
================================= */

#define LED_STRIP_GPIO      11
#define LED_STRIP_COUNT     5

/* ================================
   LOW LEVEL API
   (Normally used internally)
================================= */

/**
 * @brief Initialize WS2812B driver
 */
esp_err_t ws2812b_init(void);

/**
 * @brief Transmit pixel buffer to strip
 */
esp_err_t ws2812b_refresh(void);

/**
 * @brief Set single LED color
 */
void ws2812b_set_pixel(uint32_t index,
                       uint8_t r,
                       uint8_t g,
                       uint8_t b);

/**
 * @brief Set all LEDs same color
 */
void ws2812b_set_all(uint8_t r,
                     uint8_t g,
                     uint8_t b);

/**
 * @brief Clear all LEDs
 */
void ws2812b_clear(void);

/* ================================
   TASK BASED PUBLIC API
================================= */

/**
 * @brief Start WS2812B FreeRTOS task
 * Call once from app_main()
 */
void ws2812b_start_task(void);

/**
 * @brief Set strip color from any task
 * Thread-safe (uses queue)
 */
void ws2812b_set_color(uint8_t r,
                       uint8_t g,
                       uint8_t b);

#ifdef __cplusplus
}
#endif

#endif /* WS2812B_H */
