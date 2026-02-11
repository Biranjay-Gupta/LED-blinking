/**
 * @file ws2812b.c
 * @brief WS2812B LED Strip Driver with FreeRTOS Task Support
 */

#include "ws2812b.h"
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/rmt_tx.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "globals.h"
static const char *TAG = "WS2812B";

/* ================================
   WS2812 TIMING CONFIG
================================= */

#define LED_STRIP_RMT_RES_HZ  (10 * 1000 * 1000)
#define WS2812_T0H_NS         350
#define WS2812_T0L_NS         900
#define WS2812_T1H_NS         900
#define WS2812_T1L_NS         350
#define WS2812_RESET_US       300

/* ================================
   INTERNAL STATE
================================= */

static rmt_channel_handle_t led_chan = NULL;
static rmt_encoder_handle_t led_encoder = NULL;
static uint8_t led_strip_pixels[LED_STRIP_COUNT * 3];



/* ================================
   LED COLOR STRUCT
================================= */



/* ================================
   RMT ENCODER STRUCT
================================= */

typedef struct {
    rmt_encoder_t base;
    rmt_encoder_t *bytes_encoder;
    rmt_encoder_t *copy_encoder;
    int state;
    rmt_symbol_word_t reset_code;
} rmt_led_strip_encoder_t;

/* ================================
   RMT ENCODER IMPLEMENTATION
================================= */

static size_t rmt_encode_led_strip(rmt_encoder_t *encoder,
                                   rmt_channel_handle_t channel,
                                   const void *primary_data,
                                   size_t data_size,
                                   rmt_encode_state_t *ret_state)
{
    rmt_led_strip_encoder_t *led_encoder =
        __containerof(encoder, rmt_led_strip_encoder_t, base);

    rmt_encode_state_t session_state = RMT_ENCODING_RESET;
    rmt_encode_state_t state = RMT_ENCODING_RESET;
    size_t encoded_symbols = 0;

    switch (led_encoder->state) {
    case 0:
        encoded_symbols += led_encoder->bytes_encoder->encode(
            led_encoder->bytes_encoder, channel,
            primary_data, data_size, &session_state);

        if (session_state & RMT_ENCODING_COMPLETE)
            led_encoder->state = 1;

        if (session_state & RMT_ENCODING_MEM_FULL) {
            state |= RMT_ENCODING_MEM_FULL;
            goto out;
        }

    case 1:
        encoded_symbols += led_encoder->copy_encoder->encode(
            led_encoder->copy_encoder, channel,
            &led_encoder->reset_code,
            sizeof(led_encoder->reset_code), &session_state);

        if (session_state & RMT_ENCODING_COMPLETE) {
            led_encoder->state = RMT_ENCODING_RESET;
            state |= RMT_ENCODING_COMPLETE;
        }

        if (session_state & RMT_ENCODING_MEM_FULL) {
            state |= RMT_ENCODING_MEM_FULL;
            goto out;
        }
    }

out:
    *ret_state = state;
    return encoded_symbols;
}

static esp_err_t rmt_del_led_strip_encoder(rmt_encoder_t *encoder)
{
    rmt_led_strip_encoder_t *led_encoder =
        __containerof(encoder, rmt_led_strip_encoder_t, base);

    rmt_del_encoder(led_encoder->bytes_encoder);
    rmt_del_encoder(led_encoder->copy_encoder);
    free(led_encoder);
    return ESP_OK;
}

static esp_err_t rmt_led_strip_encoder_reset(rmt_encoder_t *encoder)
{
    rmt_led_strip_encoder_t *led_encoder =
        __containerof(encoder, rmt_led_strip_encoder_t, base);

    rmt_encoder_reset(led_encoder->bytes_encoder);
    rmt_encoder_reset(led_encoder->copy_encoder);
    led_encoder->state = RMT_ENCODING_RESET;

    return ESP_OK;
}

static esp_err_t rmt_new_led_strip_encoder(rmt_encoder_handle_t *ret_encoder)
{
    esp_err_t ret = ESP_OK;

    rmt_led_strip_encoder_t *led_encoder =
        calloc(1, sizeof(rmt_led_strip_encoder_t));
    if (!led_encoder)
        return ESP_ERR_NO_MEM;

    led_encoder->base.encode = rmt_encode_led_strip;
    led_encoder->base.del = rmt_del_led_strip_encoder;
    led_encoder->base.reset = rmt_led_strip_encoder_reset;

    rmt_bytes_encoder_config_t bytes_encoder_config = {
        .bit0 = {
            .level0 = 1,
            .duration0 = WS2812_T0H_NS * LED_STRIP_RMT_RES_HZ / 1000000000ULL,
            .level1 = 0,
            .duration1 = WS2812_T0L_NS * LED_STRIP_RMT_RES_HZ / 1000000000ULL,
        },
        .bit1 = {
            .level0 = 1,
            .duration0 = WS2812_T1H_NS * LED_STRIP_RMT_RES_HZ / 1000000000ULL,
            .level1 = 0,
            .duration1 = WS2812_T1L_NS * LED_STRIP_RMT_RES_HZ / 1000000000ULL,
        },
        .flags.msb_first = 1
    };

    ESP_ERROR_CHECK(rmt_new_bytes_encoder(&bytes_encoder_config,
                                          &led_encoder->bytes_encoder));

    rmt_copy_encoder_config_t copy_config = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy_config,
                                         &led_encoder->copy_encoder));

    uint32_t reset_ticks =
        LED_STRIP_RMT_RES_HZ / 1000000 * WS2812_RESET_US;

    led_encoder->reset_code = (rmt_symbol_word_t){
        .level0 = 0, .duration0 = reset_ticks,
        .level1 = 0, .duration1 = reset_ticks,
    };

    *ret_encoder = &led_encoder->base;
    return ret;
}

/* ================================
   LOW LEVEL FUNCTIONS
================================= */

esp_err_t ws2812b_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LED_STRIP_GPIO),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io_conf);

    rmt_tx_channel_config_t tx_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = LED_STRIP_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = LED_STRIP_RMT_RES_HZ,
        .trans_queue_depth = 4,
    };

    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_config, &led_chan));
    ESP_ERROR_CHECK(rmt_new_led_strip_encoder(&led_encoder));
    ESP_ERROR_CHECK(rmt_enable(led_chan));

    memset(led_strip_pixels, 0, sizeof(led_strip_pixels));
    return ESP_OK;
}

esp_err_t ws2812b_refresh(void)
{
    rmt_transmit_config_t tx_config = { .loop_count = 0 };

    ESP_ERROR_CHECK(rmt_transmit(
        led_chan, led_encoder,
        led_strip_pixels,
        sizeof(led_strip_pixels),
        &tx_config));

    ESP_ERROR_CHECK(rmt_tx_wait_all_done(led_chan, portMAX_DELAY));
    return ESP_OK;
}

void ws2812b_set_pixel(uint32_t index,
                       uint8_t r, uint8_t g, uint8_t b)
{
    if (index < LED_STRIP_COUNT) {
        led_strip_pixels[index * 3 + 0] = g;
        led_strip_pixels[index * 3 + 1] = r;
        led_strip_pixels[index * 3 + 2] = b;
    }
}

void ws2812b_set_all(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint32_t i = 0; i < LED_STRIP_COUNT; i++)
        ws2812b_set_pixel(i, r, g, b);
}

void ws2812b_clear(void)
{
    memset(led_strip_pixels, 0, sizeof(led_strip_pixels));
    ws2812b_refresh();
}

/* ================================
   LED TASK
================================= */

static void led_task(void *arg)
{
    led_color_t color;

    ws2812b_init();
    ws2812b_clear();


    while (1)
    {
        if (xQueueReceive(led_queue, &color, portMAX_DELAY))
        {
            ws2812b_set_all(color.r, color.g, color.b);
            ws2812b_refresh();
        }
    }
}

/* ================================
   PUBLIC TASK START
================================= */

void ws2812b_start_task(void)
{
    if (led_task_handle == NULL)
    {
        xTaskCreate(
            led_task,
            "led_task",
            4096,
            NULL,
            5,
            &led_task_handle
        );
    }
}

