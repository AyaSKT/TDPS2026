/**
 * @file radar_ld2451.c
 * @brief HLK-LD2451 雷达驱动实现
 *
 * 本文件实现要点：
 *   1. 命令构造/发送：按《串口通信协议 V1.03》表 2/3 组帧
 *   2. ACK 等待：按同协议表 4/5 解析 ACK
 *   3. 上报帧解析：按协议 1.3.1 节，使用简易状态机匹配
 *      帧头 F4 F3 F2 F1 和帧尾 F8 F7 F6 F5
 *   4. 后台任务：独立 FreeRTOS 任务持续读 UART，缓存并解析
 *
 * 注意：
 *   - 雷达串口数据为小端格式（datasheet 1.1.1）
 *   - 任何配置命令前必须先发"使能配置"(0x00FF)
 *   - 配置完毕后需要发"结束配置"(0x00FE)才能恢复上报
 */

#include "radar_ld2451.h"
#include "app_config.h"

#include <string.h>
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "LD2451";

/* ------------------------------------------------------------
 *                        协议常量
 * ------------------------------------------------------------ */

/* 配置/ACK 帧头尾 */
static const uint8_t CMD_HEADER[4]  = {0xFD, 0xFC, 0xFB, 0xFA};
static const uint8_t CMD_FOOTER[4]  = {0x04, 0x03, 0x02, 0x01};
/* 上报帧头尾 */
static const uint8_t REP_HEADER[4]  = {0xF4, 0xF3, 0xF2, 0xF1};
static const uint8_t REP_FOOTER[4]  = {0xF8, 0xF7, 0xF6, 0xF5};

/* 命令字（小端写入时记得低字节在前） */
#define CMD_ENABLE_CONFIG     0x00FF
#define CMD_END_CONFIG        0x00FE
#define CMD_SET_DETECT_PARAM  0x0002
#define CMD_SET_SENSITIVITY   0x0003
#define CMD_QUERY_FIRMWARE    0x00A0

/* UART 接收环形缓冲 */
#define RX_RING_SIZE       1024
#define TX_RING_SIZE       256
/* 单帧最大长度（目标最多假定 8 个 -> 2+8*5=42 字节帧内数据 + 头尾+len = 52） */
#define FRAME_MAX_LEN      128
/* 等待 ACK 最长时间（datasheet 未明确，取 500ms 兜底） */
#define ACK_TIMEOUT_MS     500

static ld2451_report_cb_t s_user_cb = NULL;

/* ------------------------------------------------------------
 *                     帧构造 / 发送辅助
 * ------------------------------------------------------------ */

/**
 * 构造一个完整的命令帧并通过 UART 发送。
 * 帧格式：FD FC FB FA | len(LE 2B) | [cmd_le(2B) + value(N B)] | 04 03 02 01
 *
 * @param cmd     命令字（主机字节序，内部会转小端）
 * @param value   命令值缓冲（可为 NULL）
 * @param vlen    命令值长度
 */
static esp_err_t ld2451_send_cmd(uint16_t cmd, const uint8_t *value, size_t vlen)
{
    uint8_t buf[FRAME_MAX_LEN];
    size_t  idx = 0;
    uint16_t frame_data_len = 2 + vlen;      /* cmd 2B + value */

    memcpy(&buf[idx], CMD_HEADER, 4); idx += 4;
    buf[idx++] = (uint8_t)(frame_data_len & 0xFF);
    buf[idx++] = (uint8_t)(frame_data_len >> 8);
    buf[idx++] = (uint8_t)(cmd & 0xFF);
    buf[idx++] = (uint8_t)(cmd >> 8);
    if (value && vlen) {
        memcpy(&buf[idx], value, vlen);
        idx += vlen;
    }
    memcpy(&buf[idx], CMD_FOOTER, 4); idx += 4;

    int written = uart_write_bytes(RADAR_UART_PORT, (const char *)buf, idx);
    if (written != (int)idx) {
        ESP_LOGE(TAG, "发送命令 0x%04X 失败 (写入 %d/%u)", cmd, written, (unsigned)idx);
        return ESP_FAIL;
    }
    ESP_LOGD(TAG, "已下发命令 0x%04X (len=%u)", cmd, (unsigned)idx);
    return ESP_OK;
}

/**
 * 从 UART 中等待并匹配一条 ACK 帧。
 * ACK 帧格式：FD FC FB FA | len(LE 2B) | [ (cmd|0x0100) 2B + ret(N B) ] | 04 03 02 01
 * 简化实现：在超时时间内持续读字节 -> 环形缓冲 -> 扫描匹配头尾。
 *
 * @param expect_cmd  期望匹配的发送命令字（ACK 的命令字 = expect_cmd | 0x0100）
 * @param ret_buf     可选，输出 ACK 的 "返回值" 部分（不含命令字）
 * @param ret_cap     ret_buf 容量
 * @param ret_len     返回实际写入长度
 * @return            ESP_OK: ACK 状态 = 成功
 *                    ESP_FAIL: 超时 / ACK 状态失败 / 解析失败
 */
static esp_err_t ld2451_wait_ack(uint16_t expect_cmd,
                                 uint8_t *ret_buf, size_t ret_cap, size_t *ret_len)
{
    uint8_t  local[FRAME_MAX_LEN];
    size_t   have = 0;
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(ACK_TIMEOUT_MS);

    const uint16_t expect_ack_cmd = expect_cmd | 0x0100;

    while (xTaskGetTickCount() < deadline) {
        uint8_t ch;
        int n = uart_read_bytes(RADAR_UART_PORT, &ch, 1, pdMS_TO_TICKS(20));
        if (n <= 0) continue;
        if (have < sizeof(local)) {
            local[have++] = ch;
        } else {
            /* 缓冲满了但还没匹配到，丢弃最早的字节 */
            memmove(local, local + 1, sizeof(local) - 1);
            local[sizeof(local) - 1] = ch;
        }

        /* 最短完整 ACK = 4(header)+2(len)+2(cmd)+2(status)+4(footer)=14 */
        while (have >= 14) {
            /* 找帧头 */
            size_t i;
            for (i = 0; i + 4 <= have; i++) {
                if (memcmp(&local[i], CMD_HEADER, 4) == 0) break;
            }
            if (i + 4 > have) {
                /* 没找到完整头，压缩缓冲保留最后 3 字节 */
                if (have > 3) {
                    memmove(local, local + have - 3, 3);
                    have = 3;
                }
                break;
            }
            /* 丢弃头之前的垃圾 */
            if (i > 0) {
                memmove(local, local + i, have - i);
                have -= i;
            }
            if (have < 6) break;   /* 需要等 len 字段到达 */
            uint16_t flen = (uint16_t)local[4] | ((uint16_t)local[5] << 8);
            size_t total = 4 + 2 + flen + 4;
            if (total > sizeof(local)) {
                /* 帧声明长度异常，丢弃帧头 1 字节继续找 */
                memmove(local, local + 1, have - 1);
                have -= 1;
                continue;
            }
            if (have < total) break;  /* 等数据到齐 */

            /* 校验帧尾 */
            if (memcmp(&local[4 + 2 + flen], CMD_FOOTER, 4) != 0) {
                memmove(local, local + 1, have - 1);
                have -= 1;
                continue;
            }

            /* 解析 ACK 命令字 */
            uint16_t ack_cmd = (uint16_t)local[6] | ((uint16_t)local[7] << 8);
            if (ack_cmd != expect_ack_cmd) {
                /* 不是我们等的 ACK，跳过整个帧继续 */
                memmove(local, local + total, have - total);
                have -= total;
                continue;
            }

            /* 返回值区 = 从 offset 8 开始，长度 flen-2 */
            size_t val_len = flen - 2;
            if (val_len < 2) {
                ESP_LOGW(TAG, "ACK 长度异常 (cmd=0x%04X len=%u)", expect_cmd, (unsigned)val_len);
                return ESP_FAIL;
            }
            /* 前 2 字节是 ACK 状态：0 成功 / 1 失败（小端） */
            uint16_t status = (uint16_t)local[8] | ((uint16_t)local[9] << 8);
            if (ret_buf && ret_cap > 0) {
                size_t copy_len = (val_len - 2) < ret_cap ? (val_len - 2) : ret_cap;
                memcpy(ret_buf, &local[10], copy_len);
                if (ret_len) *ret_len = copy_len;
            } else if (ret_len) {
                *ret_len = 0;
            }
            return (status == 0) ? ESP_OK : ESP_FAIL;
        }
    }

    ESP_LOGW(TAG, "等待 ACK(cmd=0x%04X) 超时", expect_cmd);
    return ESP_ERR_TIMEOUT;
}

/* ------------------------------------------------------------
 *                     对外 API 实现
 * ------------------------------------------------------------ */

esp_err_t ld2451_enable_config(void)
{
    /* datasheet 1.2.1：命令字 0x00FF，命令值 0x0001 (2B) */
    const uint8_t val[2] = {0x01, 0x00};
    esp_err_t err = ld2451_send_cmd(CMD_ENABLE_CONFIG, val, 2);
    if (err != ESP_OK) return err;
    return ld2451_wait_ack(CMD_ENABLE_CONFIG, NULL, 0, NULL);
}

esp_err_t ld2451_end_config(void)
{
    esp_err_t err = ld2451_send_cmd(CMD_END_CONFIG, NULL, 0);
    if (err != ESP_OK) return err;
    return ld2451_wait_ack(CMD_END_CONFIG, NULL, 0, NULL);
}

esp_err_t ld2451_set_detect_params(uint8_t max_distance_m,
                                   uint8_t direction,
                                   uint8_t min_speed_kmh,
                                   uint8_t no_target_delay_s)
{
    /* datasheet 1.2.3：命令字 0x0002，4 字节命令值 */
    uint8_t val[4] = {max_distance_m, direction, min_speed_kmh, no_target_delay_s};
    esp_err_t err = ld2451_send_cmd(CMD_SET_DETECT_PARAM, val, 4);
    if (err != ESP_OK) return err;
    return ld2451_wait_ack(CMD_SET_DETECT_PARAM, NULL, 0, NULL);
}

esp_err_t ld2451_set_sensitivity(uint8_t trigger_times, uint8_t snr_level)
{
    /* datasheet 1.2.5：命令字 0x0003，4 字节命令值(第 3/4 字节保留=0) */
    uint8_t val[4] = {trigger_times, snr_level, 0x00, 0x00};
    esp_err_t err = ld2451_send_cmd(CMD_SET_SENSITIVITY, val, 4);
    if (err != ESP_OK) return err;
    return ld2451_wait_ack(CMD_SET_SENSITIVITY, NULL, 0, NULL);
}

esp_err_t ld2451_query_firmware(void)
{
    /* datasheet 1.2.7：命令字 0x00A0，返回 2B 固件类型 + 2B 主版本 + 4B 次版本 */
    esp_err_t err = ld2451_send_cmd(CMD_QUERY_FIRMWARE, NULL, 0);
    if (err != ESP_OK) return err;
    uint8_t ret[16] = {0};
    size_t  rlen = 0;
    err = ld2451_wait_ack(CMD_QUERY_FIRMWARE, ret, sizeof(ret), &rlen);
    if (err == ESP_OK && rlen >= 8) {
        uint16_t type = (uint16_t)ret[0] | ((uint16_t)ret[1] << 8);
        uint8_t  majL = ret[2], majH = ret[3];
        uint8_t  mn0 = ret[4], mn1 = ret[5], mn2 = ret[6], mn3 = ret[7];
        ESP_LOGI(TAG, "固件: type=0x%04X version=V%u.%02u.%02X%02X%02X%02X",
                 type, majH, majL, mn3, mn2, mn1, mn0);
    }
    return err;
}

int ld2451_read_ot1(void)
{
    return gpio_get_level(RADAR_OT1_GPIO);
}

/* ------------------------------------------------------------
 *              后台接收任务：解析上报数据帧
 * ------------------------------------------------------------ */

/**
 * 解析一帧"上报数据"的帧内数据区。
 * 帧内数据：num_targets(1B) + alarm(1B) + N*5B 目标信息
 */
static void ld2451_parse_report_payload(const uint8_t *p, size_t len)
{
    if (len < 2) return;
    ld2451_report_t rep = {0};
    rep.target_count = p[0];
    rep.alarm        = p[1];

    size_t max_n = (len - 2) / 5;
    if (rep.target_count > max_n) {
        ESP_LOGW(TAG, "上报目标数量 %u 与有效数据不符，裁剪为 %u", rep.target_count, (unsigned)max_n);
        rep.target_count = (uint8_t)max_n;
    }
    if (rep.target_count > sizeof(rep.targets) / sizeof(rep.targets[0])) {
        rep.target_count = sizeof(rep.targets) / sizeof(rep.targets[0]);
    }

    for (uint8_t i = 0; i < rep.target_count; i++) {
        const uint8_t *t = &p[2 + i * 5];
        rep.targets[i].angle_deg       = (int8_t)((int)t[0] - 0x80);
        rep.targets[i].distance_m      = t[1];
        rep.targets[i].speed_direction = t[2];
        rep.targets[i].speed_kmh       = t[3];
        rep.targets[i].snr             = t[4];
    }

    /* 默认日志输出，方便初期调试 */
    if (rep.target_count == 0) {
        ESP_LOGD(TAG, "报文: 无目标 (alarm=%u)", rep.alarm);
    } else {
        ESP_LOGI(TAG, "报文: alarm=%u cnt=%u", rep.alarm, rep.target_count);
        for (uint8_t i = 0; i < rep.target_count; i++) {
            ESP_LOGI(TAG, "  T%u angle=%d° dist=%um dir=%s speed=%u km/h snr=%u",
                     i,
                     rep.targets[i].angle_deg,
                     rep.targets[i].distance_m,
                     rep.targets[i].speed_direction == 1 ? "靠近" : "远离",
                     rep.targets[i].speed_kmh,
                     rep.targets[i].snr);
        }
    }

    if (s_user_cb) s_user_cb(&rep);
}

/**
 * 后台任务：持续从 UART 读字节 -> 缓冲 -> 扫描上报帧头 -> 解析。
 * 同时跳过 ACK 帧（ACK 头=FD FC FB FA），避免干扰。
 */
static void ld2451_rx_task(void *arg)
{
    static uint8_t ring[RX_RING_SIZE];
    size_t have = 0;

    ESP_LOGI(TAG, "接收任务启动");
    for (;;) {
        uint8_t tmp[128];
        int n = uart_read_bytes(RADAR_UART_PORT, tmp, sizeof(tmp), pdMS_TO_TICKS(50));
        if (n <= 0) continue;

        /* 把新数据追加到 ring，溢出就左移 */
        if (have + n > sizeof(ring)) {
            size_t drop = have + n - sizeof(ring);
            memmove(ring, ring + drop, have - drop);
            have -= drop;
        }
        memcpy(ring + have, tmp, n);
        have += n;

        /* 循环扫描 */
        while (have >= 10) {
            /* 搜索上报帧头 F4 F3 F2 F1 */
            size_t i;
            for (i = 0; i + 4 <= have; i++) {
                if (memcmp(&ring[i], REP_HEADER, 4) == 0) break;
                /* 也吃掉 ACK 帧（头 FD FC FB FA）：遇到就当作 ACK 由 wait_ack 处理时已消费，
                   这里忽略即可 */
            }
            if (i + 4 > have) {
                /* 未找到帧头，保留最后 3 字节防止跨边界 */
                if (have > 3) {
                    memmove(ring, ring + have - 3, 3);
                    have = 3;
                }
                break;
            }
            if (i > 0) {
                memmove(ring, ring + i, have - i);
                have -= i;
            }
            if (have < 6) break;
            uint16_t flen = (uint16_t)ring[4] | ((uint16_t)ring[5] << 8);
            size_t total = 4 + 2 + flen + 4;
            if (total > sizeof(ring)) {
                /* 长度异常，丢一字节继续找 */
                memmove(ring, ring + 1, have - 1);
                have -= 1;
                continue;
            }
            if (have < total) break;   /* 等后续数据 */

            if (memcmp(&ring[4 + 2 + flen], REP_FOOTER, 4) != 0) {
                /* 帧尾不对，丢头部 1 字节 */
                memmove(ring, ring + 1, have - 1);
                have -= 1;
                continue;
            }

            /* 帧内数据 = ring[6 .. 6+flen-1] */
            ld2451_parse_report_payload(&ring[6], flen);

            /* 消费掉这一帧 */
            memmove(ring, ring + total, have - total);
            have -= total;
        }
    }
}

/* ------------------------------------------------------------
 *                        初始化入口
 * ------------------------------------------------------------ */

esp_err_t ld2451_init(ld2451_report_cb_t cb)
{
    s_user_cb = cb;

    /* 1. UART 参数配置：115200 8N1（datasheet 明确） */
    const uart_config_t uart_cfg = {
        .baud_rate  = RADAR_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(RADAR_UART_PORT,
                                        RX_RING_SIZE * 2,
                                        TX_RING_SIZE,
                                        0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RADAR_UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(RADAR_UART_PORT,
                                 RADAR_UART_TX_GPIO,
                                 RADAR_UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    /* 2. OT1 引脚配置为输入（内部不加上拉/下拉，信号由雷达主动输出） */
    gpio_config_t ot1_cfg = {
        .pin_bit_mask = 1ULL << RADAR_OT1_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&ot1_cfg));

    ESP_LOGI(TAG, "UART%d @ %d bps (TX=GPIO%d RX=GPIO%d OT1=GPIO%d)",
             RADAR_UART_PORT, RADAR_UART_BAUD,
             RADAR_UART_TX_GPIO, RADAR_UART_RX_GPIO, RADAR_OT1_GPIO);

    /* 3. 启动后台接收任务 */
    BaseType_t ok = xTaskCreate(ld2451_rx_task, "ld2451_rx",
                                4096, NULL, 6, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建接收任务失败");
        return ESP_FAIL;
    }

    return ESP_OK;
}
