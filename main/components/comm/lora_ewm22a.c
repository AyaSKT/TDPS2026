/**
 * @file lora_ewm22a.c
 * @brief EWM22A-900BWL22S LoRa 驱动实现
 *
 * 实现要点：
 *   1. UART0 初始化为 115200 8N1
 *   2. GPIO 初始化：
 *        AUX  -> 输入（上拉），用于忙/闲检测
 *        LINK -> 输入（浮空，BLE/WIFI 连接指示，本驱动不使用）
 *        WAKE -> 输出，默认拉高，低脉冲唤醒
 *   3. 等待上电自检完成（AUX 由低 -> 高）
 *   4. 发送 AT+HMODE=1\r\n，切换到 UART/LoRa 透传模式
 *      - 若模块已在透传，该字符串会被当作数据透传出去，无害
 *      - 若模块在配置模式，会收到 AT_OK 并自动重启生效
 *   5. 提供 lora_send_match_packet()：拼接比赛规定字段后透传发送
 */

#include "lora_ewm22a.h"
#include "app_config.h"

#include <string.h>
#include <stdio.h>
#include <time.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "LORA";

#define LORA_RX_RING_SIZE      1024
#define LORA_TX_RING_SIZE      1024

/* AUX 忙 -> 闲 最长等待时间 */
#define LORA_AUX_WAIT_MS       200
/* 上电复位后等待自检完成的最大时间（datasheet 没给精确值，取 1s 兜底） */
#define LORA_BOOT_WAIT_MS      1000

/* 比赛开始时刻（esp_timer_us），首次 init 时会赋值 */
static int64_t s_match_start_us = 0;

/* ------------------------------------------------------------
 *                    GPIO / UART 初始化
 * ------------------------------------------------------------ */

static void lora_gpio_init(void)
{
    /* AUX / LINK 作为输入 */
    gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << LORA_PIN_AUX) | (1ULL << LORA_PIN_LINK),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&in_cfg));

    /* WAKE 作为输出，默认拉高（保持模块工作，不进入唤醒过程） */
    gpio_config_t out_cfg = {
        .pin_bit_mask = 1ULL << LORA_PIN_WAKE,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&out_cfg));
    gpio_set_level(LORA_PIN_WAKE, 1);
}

static esp_err_t lora_uart_init(void)
{
    const uart_config_t cfg = {
        .baud_rate  = LORA_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(LORA_UART_PORT,
                                        LORA_RX_RING_SIZE,
                                        LORA_TX_RING_SIZE,
                                        0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(LORA_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(LORA_UART_PORT,
                                 LORA_UART_TX_GPIO,
                                 LORA_UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    return ESP_OK;
}

/* ------------------------------------------------------------
 *                    AUX 状态等待
 * datasheet：AUX 低=忙（收发缓冲未空 / 自检中），AUX 高=空闲可用
 * ------------------------------------------------------------ */

static esp_err_t lora_wait_aux_idle(int timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(timeout_ms)) {
        if (gpio_get_level(LORA_PIN_AUX) == 1) {
            /* 连续确认两次高电平，避免抖动 */
            vTaskDelay(pdMS_TO_TICKS(2));
            if (gpio_get_level(LORA_PIN_AUX) == 1) return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return ESP_ERR_TIMEOUT;
}

/* ------------------------------------------------------------
 *                    对外 API
 * ------------------------------------------------------------ */

int lora_read_aux(void)  { return gpio_get_level(LORA_PIN_AUX); }
int lora_read_link(void) { return gpio_get_level(LORA_PIN_LINK); }

void lora_match_mark_start(void)
{
    s_match_start_us = esp_timer_get_time();
    ESP_LOGI(TAG, "比赛开始计时锁定 (t0=%lld us)", s_match_start_us);
}

esp_err_t lora_send_raw(const uint8_t *buf, size_t len)
{
    if (!buf || len == 0) return ESP_ERR_INVALID_ARG;

    if (lora_wait_aux_idle(LORA_AUX_WAIT_MS) != ESP_OK) {
        ESP_LOGW(TAG, "AUX 长时间为低，强制发送（模块可能未就绪）");
    }

    int written = uart_write_bytes(LORA_UART_PORT, (const char *)buf, len);
    if (written != (int)len) {
        ESP_LOGE(TAG, "UART 发送失败：%d/%u", written, (unsigned)len);
        return ESP_FAIL;
    }
    /* 等待模块把数据吃进缓冲并空中发出（可选） */
    (void)lora_wait_aux_idle(LORA_AUX_WAIT_MS);
    return ESP_OK;
}

esp_err_t lora_send_match_packet(void)
{
    /* 1. 计算比赛经过时间 */
    int64_t now_us = esp_timer_get_time();
    int64_t elapsed_s = (now_us - s_match_start_us) / 1000000;
    if (elapsed_s < 0) elapsed_s = 0;
    unsigned minutes = (unsigned)(elapsed_s / 60);
    unsigned seconds = (unsigned)(elapsed_s % 60);

    /* 2. 拿当前墙钟时间（若未通过 NTP/手动设置，则是 1970 基准，但至少字段齐全） */
    time_t    t_wall = time(NULL);
    struct tm tm_w;
    localtime_r(&t_wall, &tm_w);
    char ts_buf[32];
    strftime(ts_buf, sizeof(ts_buf), "%Y-%m-%d %H:%M:%S", &tm_w);

    /* 3. 组装 payload（可根据接收端实际协议调整） */
    char payload[160];
    int n = snprintf(payload, sizeof(payload),
                     "TIME=%s;TEAM=%s;NAME=%s;ELAPSED=%02u:%02u\n",
                     ts_buf, APP_TEAM_ID_STR, APP_TEAM_NAME_STR,
                     minutes, seconds);
    if (n <= 0 || n >= (int)sizeof(payload)) {
        ESP_LOGE(TAG, "payload 组装失败 n=%d", n);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "TX[%d]: %s", n, payload);
    return lora_send_raw((const uint8_t *)payload, (size_t)n);
}

/* ------------------------------------------------------------
 *                    初始化主流程
 * ------------------------------------------------------------ */

esp_err_t lora_init(void)
{
    lora_gpio_init();
    ESP_ERROR_CHECK(lora_uart_init());

    ESP_LOGI(TAG, "UART%d @ %d bps (TX=GPIO%d RX=GPIO%d)",
             LORA_UART_PORT, LORA_UART_BAUD,
             LORA_UART_TX_GPIO, LORA_UART_RX_GPIO);
    ESP_LOGI(TAG, "AUX=GPIO%d LINK=GPIO%d WAKE=GPIO%d",
             LORA_PIN_AUX, LORA_PIN_LINK, LORA_PIN_WAKE);

    /* 给一个 WAKE 低脉冲，确保唤醒（即使当前就是工作态也无副作用） */
    gpio_set_level(LORA_PIN_WAKE, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(LORA_PIN_WAKE, 1);

    /* 等待模块完成上电自检（AUX 高） */
    esp_err_t err = lora_wait_aux_idle(LORA_BOOT_WAIT_MS);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "模块就绪 (AUX=HIGH)");
    } else {
        ESP_LOGW(TAG, "等待 AUX 空闲超时，继续运行");
    }

    /* 尝试切换到 UART/LoRa 透传模式（模式 1）。
     * 注：
     *   - 若模块当前已在模式 1，该字符串会被当作用户数据经 LoRa 发出（无害）；
     *   - 若模块当前在模式 0（配置模式），将收到 AT_OK 并重启后生效。
     *   - 用户也可用 NetAssist 等工具一次性配置模块后，将此调用注释掉。
     */
    const char *enter_pt = "AT+HMODE=1\r\n";
    uart_write_bytes(LORA_UART_PORT, enter_pt, strlen(enter_pt));
    ESP_LOGI(TAG, "已尝试发送 AT+HMODE=1 切换到透传模式");

    /* 给模块一点点时间完成可能的重启 */
    vTaskDelay(pdMS_TO_TICKS(500));

    /* 记录比赛开始时间为 init 调用时刻，可在后续调用 lora_match_mark_start() 覆盖 */
    s_match_start_us = esp_timer_get_time();

    return ESP_OK;
}
