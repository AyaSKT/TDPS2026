/**
 * @file ext_uart.c
 * @brief 预留 UART 接口实现
 */

#include "ext_uart.h"
#include "app_config.h"

#include <string.h>
#include "esp_log.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "EXT_UART";

#define EXT_RX_BUF_SIZE   512
#define EXT_TX_BUF_SIZE   512

esp_err_t ext_uart_init(void)
{
    const uart_config_t cfg = {
        .baud_rate  = EXT_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(EXT_UART_PORT,
                                        EXT_RX_BUF_SIZE * 2,
                                        EXT_TX_BUF_SIZE,
                                        0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(EXT_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(EXT_UART_PORT,
                                 EXT_UART_TX_GPIO,
                                 EXT_UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "UART%d @ %d bps (TX=GPIO%d RX=GPIO%d)",
             EXT_UART_PORT, EXT_UART_BAUD,
             EXT_UART_TX_GPIO, EXT_UART_RX_GPIO);
    return ESP_OK;
}

esp_err_t ext_uart_send(const uint8_t *data, size_t len)
{
    if (!data || len == 0) return ESP_ERR_INVALID_ARG;
    int n = uart_write_bytes(EXT_UART_PORT, (const char *)data, len);
    return (n == (int)len) ? ESP_OK : ESP_FAIL;
}

int ext_uart_read(uint8_t *buf, size_t max_len, int timeout_ms)
{
    if (!buf || max_len == 0) return -1;
    int n = uart_read_bytes(EXT_UART_PORT, buf, max_len, pdMS_TO_TICKS(timeout_ms));
    return n;
}

/* 调试用任务：把收到的字节打印出来 */
static void ext_uart_echo_task(void *arg)
{
    uint8_t buf[128];
    for (;;) {
        int n = uart_read_bytes(EXT_UART_PORT, buf, sizeof(buf) - 1,
                                pdMS_TO_TICKS(200));
        if (n > 0) {
            buf[n] = 0;
            ESP_LOGI(TAG, "RX[%d]: %s", n, (char *)buf);
        }
    }
}

void ext_uart_start_echo_task(void)
{
    xTaskCreate(ext_uart_echo_task, "ext_uart_echo",
                3072, NULL, 4, NULL);
}
