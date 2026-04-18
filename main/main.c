/**
 * @file main.c
 * @brief ESP32-S3 小车项目主入口
 *
 * 启动流程：
 *   0. WiFi+SNTP 一次性网络授时（上电就做，避免后续有网络延迟）
 *   1. 初始化 LoRa (UART0)
 *      （注：本工程已通过 sdkconfig 把 ESP_LOG 控制台切到 USB Serial/JTAG）
 *   2. 初始化 LD2451 雷达 (UART2 + OT1)
 *   3. 初始化预留 UART (UART1, IO17/18)
 *   4. 对雷达做一次基础配置（使能配置 -> 设参数 -> 结束配置）
 *   5. 标记比赛开始时刻（演示用，比赛时应由发令信号触发）
 *   6. 启动周期性 LoRa 上报演示任务
 *   7. 进入主循环监控（可扩展为小车主状态机）
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "app_config.h"
#include "radar_ld2451.h"
#include "lora_ewm22a.h"
#include "ext_uart.h"
#include "wifi_time.h"

static const char *TAG = "APP";

/**
 * 雷达上报回调：
 *   当前阶段只做日志（driver 内部也会打印一行）。
 *   后续在这里做"障碍物左右识别算法"，比如根据 angle/distance
 *   判断金属板位于车体左侧还是右侧。
 */
static void on_radar_report(const ld2451_report_t *rep)
{
    if (rep->target_count == 0) return;

    /* 预留接口示例：统计 angle < 0 vs angle > 0 的目标数量，
       比赛时可在此基础上改为置信度加权等算法。 */
       
    int left_cnt = 0, right_cnt = 0;
    for (uint8_t i = 0; i < rep->target_count; i++) {
        if (rep->targets[i].angle_deg < 0)       left_cnt++;
        else if (rep->targets[i].angle_deg > 0)  right_cnt++;
    }
    ESP_LOGI(TAG, "[识别预留] 左侧目标=%d 右侧目标=%d", left_cnt, right_cnt);
}

/**
 * 周期性 LoRa 发送任务：每 3s 发一包比赛数据。
 * 实际比赛中，应当替换为"小车过 arch 时触发发送"的逻辑。
 */
static void lora_periodic_task(void *arg)
{
    ESP_LOGI(TAG, "LoRa 周期发送任务启动");
    for (;;) {
        esp_err_t err = lora_send_match_packet();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "LoRa 发送失败: %s", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "========== TDPS ESP32-S3 小车固件启动 ==========");

    /* ---------- 0. 网络授时 ---------- */
    /* 上电立刻用 WiFi+SNTP 拉一次北京时间，拉完立刻关 WiFi。
     * 后续 lora_send_match_packet() 里的 time(NULL) 就是真实时间。
     * 就算现场没网也不要紧，elapsed 字段基于 esp_timer 仍然准确。 */
    esp_err_t time_err = wifi_time_sync_blocking(APP_WIFI_TIME_TIMEOUT_MS);
    if (time_err == ESP_OK) {
        ESP_LOGI(TAG, "网络授时完成，进入正式初始化");
    } else {
        ESP_LOGW(TAG, "网络授时失败 (%s)，继续启动，时间戳字段将不准确",
                 esp_err_to_name(time_err));
    }

    /* ---------- 1. LoRa 初始化 ---------- */
    if (lora_init() != ESP_OK) {
        ESP_LOGE(TAG, "LoRa 初始化失败");
    }

    /* ---------- 2. 雷达初始化 ---------- */
    if (ld2451_init(on_radar_report) != ESP_OK) {
        ESP_LOGE(TAG, "LD2451 初始化失败");
    }

    /* ---------- 3. 预留 UART 初始化 ---------- */
    if (ext_uart_init() != ESP_OK) {
        ESP_LOGE(TAG, "预留 UART 初始化失败");
    }
    /* 需要调试时可打开下面这行让 UART1 echo 收到的数据 */
    /* ext_uart_start_echo_task(); */

    /* ---------- 4. 雷达基础配置 ---------- */
    /* 注：LD2451 的配置参数掉电不丢失，若硬件已做过一次配置，下次开机可跳过此步。
     * 但每次上电做一次配置可确保参数正确。 */
    vTaskDelay(pdMS_TO_TICKS(200));  /* 等待雷达启动完成 */

    do {
        if (ld2451_enable_config() != ESP_OK) {
            ESP_LOGW(TAG, "雷达使能配置失败，跳过参数下发");
            break;
        }

        /* 查询固件版本 */
        (void)ld2451_query_firmware();

        /* 下发检测参数 */
        esp_err_t e1 = ld2451_set_detect_params(RADAR_DEF_MAX_DISTANCE_M,
                                                RADAR_DEF_DIRECTION,
                                                RADAR_DEF_MIN_SPEED_KMH,
                                                RADAR_DEF_NO_TARGET_DELAY_S);
        if (e1 != ESP_OK) ESP_LOGW(TAG, "下发检测参数失败");

        /* 下发灵敏度参数 */
        esp_err_t e2 = ld2451_set_sensitivity(RADAR_DEF_TRIGGER_TIMES,
                                              RADAR_DEF_SNR_LEVEL);
        if (e2 != ESP_OK) ESP_LOGW(TAG, "下发灵敏度失败");

        /* 结束配置 */
        if (ld2451_end_config() != ESP_OK) {
            ESP_LOGW(TAG, "结束配置失败");
        } else {
            ESP_LOGI(TAG, "雷达已进入工作模式");
        }
    } while (0);

    /* ---------- 5. 比赛开始计时 ---------- */
    lora_match_mark_start();

    /* ---------- 6. 启动周期发送任务 ---------- */
    xTaskCreate(lora_periodic_task, "lora_tx", 4096, NULL, 5, NULL);

    /* ---------- 7. 主循环 ---------- */
    /* 当前仅做心跳日志，后续可替换为小车主状态机。 */
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        ESP_LOGI(TAG, "[heartbeat] OT1=%d LoRa_AUX=%d LoRa_LINK=%d",
                 ld2451_read_ot1(), lora_read_aux(), lora_read_link());
    }
}
